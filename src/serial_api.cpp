#include "serial_api.hpp"
#include <cstdint>
#include <cstring>
#include <umsg.h>
#include "umsg_state.h"
#include "umsg_debug.h"
#include <mrs_lib/mutex.h>
#include <chrono>
#include <algorithm>
#include <cstdlib>
#include <termios.h>

CountingSemaphore::CountingSemaphore(int max_count)
{
    max_count_ = (max_count);
    count = 0;
};

void CountingSemaphore::aquire()
{
    std::unique_lock<std::mutex> lock(mtx);
    cv.wait(lock, [this]
            { return count > 0; });
    --count;
}

void CountingSemaphore::release()
{

    std::unique_lock<std::mutex> lock(mtx);
    if (count < max_count_)
    {
        ++count;
        cv.notify_one();
    }
}

int CountingSemaphore::getVal()
{
    std::unique_lock<std::mutex> lock(mtx);
    return count;
}

void SerialApi::initialize(const rclcpp::Node::SharedPtr& node)
{
    node_  = node;
    clock_ = node_->get_clock();
}

SerialApi::SerialApi(const rclcpp::Node::SharedPtr& node)
{
    this->initialize(node);
}

SerialApi::SerialApi(const rclcpp::Node::SharedPtr& node, std::string dev, int baudrate)
{
    this->initialize(node);

    dev_      = dev;
    baudrate_ = baudrate;

    if (!ser_.connect(dev, baudrate, false))
    {
        /*Not fatal - SerialRead keeps retrying, hw_api may be started before the FCU is plugged in*/
        RCLCPP_ERROR(node_->get_logger(),"could not open serial port %s (errno %d) - retrying", dev.c_str(), ser_.last_errno_);
    }
    else 
    {
         port_connected_.store(true);
         RCLCPP_INFO(node_->get_logger(),"Connected to %s", dev.c_str());
    }

    q_lock_ = std::make_unique<CountingSemaphore>(max_packets_in_q);
}

void SerialApi::calculateDelay(umsg_state_HeartbeatResponse_t heartbeat, const rclcpp::Time& arrival_time_steady)
{
    auto [start_time_sim, start_time_steady, sequential] = mrs_lib::get_mutexed(mutex_sync_time, sync_time_simulation_ROS_send, sync_time_steady_clock_ROS_send, sequence_number);

    // Check sequence number validity
    if (heartbeat.seq_num != sequential - 1) {
        RCLCPP_ERROR(node_->get_logger(), "[SYNC] Mismatch! Got: %u, Expected: %u", heartbeat.seq_num, sequential - 1);
        return;
    }

    // Get current snapshots of both clocks
    rclcpp::Time now_sim = node_->now();           // Current Simulation Time
    rclcpp::Time now_steady = rclcpp::Clock(RCL_STEADY_TIME).now(); // Current Wall/Kernel Time

    // Calculate how long ago the packet arrived (Processing Latency)
    //    (e.g., Packet arrived 50us ago at the kernel)
    rclcpp::Duration age_of_packet = now_steady - arrival_time_steady;

    // Project Simulation Time backwards to the arrival moment
    //    "What was the Sim Time when the packet actually hit the UART?"
    rclcpp::Time arrival_time_sim = now_sim - age_of_packet;

    // Calculate Raw RTT for THIS packet
    double current_rtt_ms = static_cast<double>((arrival_time_steady - start_time_steady).nanoseconds()) / 1e6;

    // Hard RTT limit: the offset error is up to RTT/2, so a slow heartbeat is never used - neither for the offset
    // initialization after a (re)connect, where the RTT window is still empty and nothing else would reject it, nor for
    // updates. Typical case: requests sent while the rebooting FCU is not yet parsing USB are answered together seconds
    // later (seen: RTT 963 ms -> offset ~480 ms off -> FCU rejected ~1 s of sensor data as future-stamped). Not entered into
    // the RTT window, isSynced() stays false until the first fast heartbeat
    if (!(current_rtt_ms > 0.0) || current_rtt_ms > SYNC_MAX_RTT_MS) {
        RCLCPP_WARN(node_->get_logger(), "[SYNC] Seq: %u, Ignored slow heartbeat (RTT: %.2f ms > hard limit %.1f ms)",
                    heartbeat.seq_num, current_rtt_ms, SYNC_MAX_RTT_MS);
        return;
    }

    // 5. Gatekeeper: Is this a "Lucky Packet"?
    // We only trust the time calculation if the RTT is close to the physical minimum.
    // The minimum is taken over a sliding window of the last SYNC_WINDOW_SIZE heartbeats (this one included), so it
    // follows the link upwards too - a single exceptionally fast heartbeat cannot block all later updates
    rtt_buffer_.push_back(current_rtt_ms);
    while (rtt_buffer_.size() > SYNC_WINDOW_SIZE) rtt_buffer_.pop_front();
    historical_min_rtt_ = *std::min_element(rtt_buffer_.begin(), rtt_buffer_.end());

    // Allow a small margin (e.g., 30% or 1ms) above the best-ever RTT
    double acceptance_threshold = historical_min_rtt_ * 1.3; 

    if (current_rtt_ms <= acceptance_threshold) {

        // 6. Calculate Offset relative to SIMULATION TIME
        // Offset = (Sim_Arrival) - (FCU_Time) - (One_Way_Delay)
        // We assume One_Way_Delay is roughly RTT / 2
        int64_t sim_ns = arrival_time_sim.nanoseconds();
        int64_t fcu_ns = static_cast<int64_t>(heartbeat.timestamp_arrived) * 1000;
        int64_t rtt_ns = static_cast<int64_t>(current_rtt_ms * 1e6);

        int64_t raw_offset_ns = sim_ns - fcu_ns - (rtt_ns / 2);

        if (!offset_initialized_.load()) {
            smoothed_offset_ns_.store(raw_offset_ns);
            offset_initialized_.store(true);
            offset_jump_pending_ = false;
            RCLCPP_INFO(node_->get_logger(), "[SYNC] Seq: %u, Offset initialized: %ld ns", heartbeat.seq_num, raw_offset_ns);
        } else if (std::llabs(raw_offset_ns - smoothed_offset_ns_.load()) > OFFSET_JUMP_REINIT_NS) {
            /*FCU or sim clock restarted/jumped without a port disconnect - averaging would take tens of seconds, during
              which the FCU rejects all sensor data as implausibly stamped. A single heartbeat is not trusted (corrupted
              timestamp_arrived), the jump must be confirmed by the next lucky heartbeat*/
            if (offset_jump_pending_ && (std::llabs(raw_offset_ns - offset_jump_candidate_ns_) <= OFFSET_JUMP_CONFIRM_NS)) {
                RCLCPP_WARN(node_->get_logger(), "[SYNC] Seq: %u, Offset jump %ld ns confirmed (clock restart?) - re-initialized",
                            heartbeat.seq_num, raw_offset_ns - smoothed_offset_ns_.load());
                smoothed_offset_ns_.store(raw_offset_ns);
                offset_jump_pending_ = false;
            } else {
                RCLCPP_WARN(node_->get_logger(), "[SYNC] Seq: %u, Offset jump %ld ns - candidate, waiting for confirmation",
                            heartbeat.seq_num, raw_offset_ns - smoothed_offset_ns_.load());
                offset_jump_candidate_ns_ = raw_offset_ns;
                offset_jump_pending_      = true;
            }
        } else {
            /*Agrees with the current offset - a pending jump candidate was a lone outlier*/
            if (offset_jump_pending_) {
                RCLCPP_WARN(node_->get_logger(), "[SYNC] Seq: %u, Offset jump candidate discarded (outlier)", heartbeat.seq_num);
                offset_jump_pending_ = false;
            }
            // Apply EWMA to the OFFSET
            int64_t new_offset = static_cast<int64_t>((alpha * raw_offset_ns) + ((1.0 - alpha) * smoothed_offset_ns_.load()));
            smoothed_offset_ns_.store(new_offset);
        }
        
        RCLCPP_INFO(node_->get_logger(), "[SYNC] Seq: %u, Updated Offset: %ld ns | RTT: %.2f ms", heartbeat.seq_num, smoothed_offset_ns_.load(), current_rtt_ms);

    } else {
        RCLCPP_WARN(node_->get_logger(), "[SYNC] Seq: %u, Ignored Jittery Packet (RTT: %.2f > Limit: %.2f)", heartbeat.seq_num, current_rtt_ms, acceptance_threshold);
        // We do NOT update smoothed_offset_ns_. We keep using the old stable one.
    }
}

//Convert ROS Time -> FCU Time (e.g., for sending commands)
uint64_t SerialApi::RosToFcu(const rclcpp::Time &rosTime)
{
    // Formula: T_fcu = T_ros - Offset
    // We work in Nanoseconds to preserve precision, then convert to Micros at the end.
    
    int64_t ros_ns = rosTime.nanoseconds();
    
    // We subtract the smoothed offset (Sim - HW)
    int64_t fcu_ns = ros_ns - smoothed_offset_ns_;
    
    // Convert Nanoseconds -> Microseconds (Divide by 1000)
    uint64_t fcu_us = static_cast<uint64_t>(fcu_ns / 1000);
    
    return fcu_us; 
}

// Convert FCU Time -> ROS Time (e.g., for stamping motor command data)
rclcpp::Time SerialApi::FcuToRos(const uint64_t &FcuTime_us)
{
    if (!offset_initialized_) {
        return node_->now(); // Fallback if no sync yet
    }

    // Formula: T_ros = T_fcu + Offset
    
    // 1. Convert Input (Micros) -> Nanoseconds
    int64_t fcu_ns = static_cast<int64_t>(FcuTime_us) * 1000;
    
    // 2. Apply the Smoothed Offset
    int64_t ros_ns = fcu_ns + smoothed_offset_ns_;
    
    // 3. Return as ROS Time
    return rclcpp::Time(ros_ns, RCL_STEADY_TIME);
}

void SerialApi::timerSync()
{

    RCLCPP_INFO_ONCE(node_->get_logger(),"[SerialApi]: Sync timer spinning");

    auto sequential = mrs_lib::get_mutexed(mutex_sync_time, sequence_number);

    umsg_MessageToTransfer msgTransfer;
    umsg_state_HeartbeatRequest_t msgHbtRequest;

    /*uint8_t rawSync[64] = {
    // --- Header (8 bytes) ---
    0x4D, 0x52, 0x04, 0x06, 0x38, 0x00, 0x00, 0x00,

    // --- Payload (8 bytes) ---
    // timestamp_arrived (4 bytes) + seq_numsync (4 bytes)
    0x00, 0x00, 0x00, 0x00, 0xAA, 0xBB, 0xCC, 0xDD,

    // --- Extra / Padding (48 bytes) ---
    // Filled with zeros to reach 64 bytes total
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    };*/

    //Fill messsage header
    msgTransfer.s.sync0 = 'M';
    msgTransfer.s.sync1 = 'R';
    msgTransfer.s.msg_class = UMSG_STATE;
    msgTransfer.s.msg_type = STATE_HEARTBEAT_REQUEST;

    //Set HBT request
    msgHbtRequest.seq_num = sequential;
    msgHbtRequest.timestamp_arrived = 0;
    //Serialize message into payload buffer
    uint32_t payload_len = umsg_state_HeartbeatRequest_serialize(&msgHbtRequest, msgTransfer.s.payload);
    msgTransfer.s.len = UMSG_HEADER_SIZE + payload_len + UMSG_CRC_SIZE;
    umsg_appendCRC(msgTransfer.raw, msgTransfer.s.len);

    sequential += 1;

    rclcpp::Time curr_time_simulation = clock_->now();
    rclcpp::Time curr_time_steady = steady_clock_.now();
    const uint64_t tx_mark = sendPacket(msgTransfer);

    /*Remember the stream position of this request - compared with LinkStats.rx_bytes of the same seq_num*/
    {
        std::scoped_lock lock(link_mutex_);
        link_tx_marks_[msgHbtRequest.seq_num % LINK_TX_MARKS] = LinkTxMark{msgHbtRequest.seq_num, tx_mark, true};
    }
    mrs_lib::set_mutexed(mutex_sync_time, std::tuple(curr_time_simulation, curr_time_steady, sequential), std::forward_as_tuple(sync_time_simulation_ROS_send, sync_time_steady_clock_ROS_send, sequence_number));

    RCLCPP_INFO(node_->get_logger(), "[SerialApi]: Sync time message sent, sequence number %u", msgHbtRequest.seq_num);

    /*------- DEBUG - PRINT MESSAGE AS HEX STRING -------*/
    //std::stringstream ss;
    //ss << std::hex << std::setfill('0');
    //for (auto byte : msg.raw) 
    //{
    //    ss << std::setw(2) << static_cast<int>(byte) << " ";
    //}

    //RCLCPP_INFO(node_->get_logger(), "Hex: %s", ss.str().c_str());

    return;
}

bool SerialApi::isSynced()
{
    return offset_initialized_.load();
}

void SerialApi::pin_to_core(pthread_t thread, int core_id) 
{
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(core_id, &cpuset);
    pthread_setaffinity_np(thread, sizeof(cpu_set_t), &cpuset);
}

void SerialApi::startSerialApiThreads()
{
    /*Allocate Memory (Heap)*/
    rx_data_ring_buffer_.resize(RX_BUFFER_SIZE);
    rx_timestamp_ring_buffer_.resize(RX_BUFFER_SIZE);

    RCLCPP_INFO(node_->get_logger(), "[SerialApi]: rx_ring_buffer initialized");
    
    /*Create threads*/
    serReadThread_ = std::thread([this]{ this->SerialRead(); }); 
    recvThread_ = std::thread([this]{ this->Parser(); });
    tx_serial_thread_= std::thread([this]{ this->TxThreadLoop(); });

    /*Pin threads to different cores*/
    pin_to_core(serReadThread_.native_handle(), 2);
    pin_to_core(recvThread_.native_handle(), 3);

    RCLCPP_INFO(node_->get_logger(), "[SerialApi]: threads started and pinned");
}

void SerialApi::startSyncTimer()
{
    using namespace std::chrono_literals;

    timer_sync_ = node_->create_wall_timer(1s, std::bind(&SerialApi::timerSync, this));
}

umsg_MessageToTransfer SerialApi::waitForPacket()
{
    /*Semaphore counts the queued messages, the mutex protects the queue itself - Parser thread pushes while the
      messageParser thread pops, std::queue is not thread safe*/
    q_lock_->aquire();
    std::scoped_lock lock(outQ_mutex_);
    umsg_MessageToTransfer msg = outQ_.front();
    outQ_.pop();
    return msg;
}

uint64_t SerialApi::sendPacket(umsg_MessageToTransfer &msg)
{
    std::unique_lock lock(tx_serial_mutex_);
    tx_queue_.insert(tx_queue_.end(), msg.raw, msg.raw + msg.s.len);
    /*Counted at enqueue under the queue mutex - the TX thread writes the queue in this order, so this is the byte stream
      position the FCU sees*/
    tx_stream_bytes_ += msg.s.len;
    return tx_stream_bytes_;
}

void SerialApi::handleLinkStats(const umsg_debug_LinkStats_t& stats)
{
    LinkTxMark mark;
    {
        std::scoped_lock lock(link_mutex_);
        mark = link_tx_marks_[stats.seq_num % LINK_TX_MARKS];
    }

    if (!mark.valid || (mark.seq_num != stats.seq_num))
    {
        RCLCPP_WARN(node_->get_logger(), "[LINK] LinkStats seq %u has no matching HeartbeatRequest (too old or corrupted)", stats.seq_num);
        return;
    }

    LinkCounters now;
    now.pc_tx_bytes      = mark.tx_bytes;
    now.pc_tx_failed     = tx_failed_bytes_.load();
    now.fcu_rx_bytes     = stats.rx_bytes;
    now.fcu_overflow     = stats.rx_overflow_bytes;
    now.fcu_garbage      = stats.garbage_bytes;
    now.fcu_rejected_ts  = stats.rejected_timestamp_cnt;
    now.fcu_rejected_val = stats.rejected_value_cnt;

    /*Baseline on the first report and after an FCU reboot (its counters start from 0 at boot, the PC counts since start)*/
    const bool fcu_restarted = link_baseline_valid_ && (now.fcu_rx_bytes < link_last_.fcu_rx_bytes);
    if (!link_baseline_valid_ || fcu_restarted)
    {
        if (fcu_restarted)
        {
            RCLCPP_WARN(node_->get_logger(), "[LINK] FCU counters went backwards (FCU reboot?) - new baseline at seq %u", stats.seq_num);
        }
        link_baseline_       = now;
        link_last_           = now;
        link_last_missing_   = 0;
        link_baseline_valid_ = true;
        RCLCPP_INFO(node_->get_logger(), "[LINK] Baseline at seq %u (PC sent %lu B, FCU consumed %lu B)", stats.seq_num, now.pc_tx_bytes, now.fcu_rx_bytes);
        return;
    }

    /*Since baseline: missing = bytes the PC queued up to this request that the FCU parser never consumed
                      = dropped by FCU ring overflow + lost on the way (PC write failure, URB cancel, USB)*/
    const uint64_t sent    = now.pc_tx_bytes - link_baseline_.pc_tx_bytes;
    const uint64_t rx      = now.fcu_rx_bytes - link_baseline_.fcu_rx_bytes;
    const int64_t  missing = static_cast<int64_t>(sent) - static_cast<int64_t>(rx);
    const uint64_t overflow   = now.fcu_overflow     - link_baseline_.fcu_overflow;
    const uint64_t garbage    = now.fcu_garbage      - link_baseline_.fcu_garbage;
    const uint64_t rej_ts     = now.fcu_rejected_ts  - link_baseline_.fcu_rejected_ts;
    const uint64_t rej_val    = now.fcu_rejected_val - link_baseline_.fcu_rejected_val;
    const uint64_t tx_failed  = now.pc_tx_failed     - link_baseline_.pc_tx_failed;

    const bool changed = (missing != link_last_missing_) ||
                         (now.fcu_overflow     != link_last_.fcu_overflow) ||
                         (now.fcu_garbage      != link_last_.fcu_garbage) ||
                         (now.fcu_rejected_ts  != link_last_.fcu_rejected_ts) ||
                         (now.fcu_rejected_val != link_last_.fcu_rejected_val) ||
                         (now.pc_tx_failed     != link_last_.pc_tx_failed);

    if (changed)
    {
        /*overflow may include bytes sent after the request (ISR runs ahead of the parser), so missing - overflow is a lower
          bound of the bytes lost on the way*/
        RCLCPP_WARN(node_->get_logger(),
                    "[LINK] seq %u: missing %ld B (+%ld) | FCU overflow %lu B, garbage %lu B, rejected ts %lu / val %lu | PC write failed %lu B | sent %lu B",
                    stats.seq_num, missing, missing - link_last_missing_, overflow, garbage, rej_ts, rej_val, tx_failed, sent);
    }
    else
    {
        RCLCPP_INFO_THROTTLE(node_->get_logger(), steady_clock_, 10000,
                             "[LINK] seq %u: OK - sent %lu B, missing %ld B, garbage %lu B, overflow %lu B", stats.seq_num, sent, missing, garbage, overflow);
    }

    link_last_         = now;
    link_last_missing_ = missing;
}

void SerialApi::TxThreadLoop() 
{
    std::vector<uint8_t> bulk_buffer;
    bulk_buffer.reserve(512);

    while (rclcpp::ok()) 
    {
        // Wait 100us to accumulate data. 
        // This is SAFE now because we are sending ONE big packet, 
        // so we don't care if the OS wakes us up slightly early or late.
        std::this_thread::sleep_for(std::chrono::microseconds(TIME_BETWEEN_PACKETS_US));

        //if(bytes_sent_>=500000)
        //{
        //    RCLCPP_INFO_ONCE(node_->get_logger(), "[SerialApi]: bytes_sent_: %u", bytes_sent_);
        //    std::unique_lock lock(tx_serial_mutex_);
        //    tx_queue_.clear();
        //    continue;
        //}
        //else
        //{
        {
            /*Hold the lock only while moving the queued data - write() below may block until the FCU accepts the data,
              sendPacket() callers (sensor callbacks) must not wait for the USB transfer*/
            std::unique_lock lock(tx_serial_mutex_);
            if (tx_queue_.empty()) continue;

            // Move all queued data to a local buffer
            bulk_buffer.assign(tx_queue_.begin(), tx_queue_.end());
            tx_queue_.clear();
        }
        //}

        // Send as ONE massive USB transaction.
        // The STM32 will receive 200+ bytes in ONE interrupt.
        // No "Short Packet" disable until the very end.
        uint8_t* raw_ptr = bulk_buffer.data();
        size_t length = bulk_buffer.size();

        bool sent = false;
        {
            std::scoped_lock port_lock(port_mutex_);
            if (!port_connected_.load())
            {
                /*FCU disconnected - drop the data (stale sensor samples are useless after the reconnect)*/
                continue;
            }
            sent = ser_.sendCharArray(raw_ptr, static_cast<int>(length));
        }

        if (!sent)
        {
            RCLCPP_ERROR_THROTTLE(node_->get_logger(), steady_clock_, 1000, "[SerialApi] TX: write to serial port failed, %zu bytes not (fully) sent", length);
            tx_failed_bytes_ += length;
        }

        bytes_sent_ += length;
        //if(bytes_sent_%100 == 0)
        //{
        //   RCLCPP_INFO(node_->get_logger(), "[SerialApi]: bytes_sent_: %u", bytes_sent_);
        //}
    }
}

// Helper to calculate buffer fullness
uint32_t SerialApi::ringBufferFull() 
{
    /*Load the HEAD*/
    uint32_t tail = rx_tail_.load(std::memory_order_acquire);
    
    /*Load the TAIL*/
    uint32_t head = rx_head_.load(std::memory_order_acquire);

    uint32_t OccupiedBytes = 0U;

    if (head >= tail)
    {
        OccupiedBytes = head - tail;
    } 
    else 
    {
        OccupiedBytes = RX_BUFFER_SIZE + head - tail;
    }

    if(OccupiedBytes > RX_BUFFER_10_PERCENT_FULL)
    {
        RCLCPP_ERROR_ONCE(node_->get_logger(), "[SerialApi] Receiver: Ring buffer 10%% full");
    }
    else if(OccupiedBytes > RX_BUFFER_25_PERCENT_FULL)
    {
        RCLCPP_ERROR_ONCE(node_->get_logger(), "[SerialApi] Receiver:Ring buffer 15%% full");
    }
    else if(OccupiedBytes > RX_BUFFER_50_PERCENT_FULL)
    {
        RCLCPP_ERROR_ONCE(node_->get_logger(), "[SerialApi] Receiver:Ring buffer 50%% full");
    }
    else if(OccupiedBytes > RX_BUFFER_75_PERCENT_FULL)
    {
        RCLCPP_ERROR_ONCE(node_->get_logger(), "[SerialApi] Receiver:Ring buffer 75%% full");
    }
    else if(OccupiedBytes > RX_BUFFER_90_PERCENT_FULL)
    {
        RCLCPP_ERROR_ONCE(node_->get_logger(), "[SerialApi] Receiver:Ring buffer 90%% full");
    }
    else
    {
        /*No action*/
    }
    
    return OccupiedBytes;
}

// Helper to calculate buffer free space
uint32_t SerialApi::ringBufferFree() 
{
    /*Load the HEAD*/
    uint32_t head = rx_head_.load(std::memory_order_acquire);

    /*Load the TAIL */
    uint32_t tail = rx_tail_.load(std::memory_order_acquire);

    uint32_t FreeBytes = 0;

    /*-1 is used as a safety gap*/
    if (head >= tail)
    {
        FreeBytes = RX_BUFFER_SIZE - head + tail - 1;
    } 
    else 
    {
        FreeBytes = tail - head - 1;
    }

    if(FreeBytes > RX_BUFFER_90_PERCENT_FULL)
    {
        RCLCPP_ERROR_ONCE(node_->get_logger(), "[SerialApi] SerialRead:Ring buffer 90%% free");
    }
    else if(FreeBytes > RX_BUFFER_75_PERCENT_FULL)
    {
        RCLCPP_ERROR_ONCE(node_->get_logger(), "[SerialApi] SerialRead:Ring buffer 75%% free");
    }
    else if(FreeBytes > RX_BUFFER_50_PERCENT_FULL)
    {
        RCLCPP_ERROR_ONCE(node_->get_logger(), "[SerialApi] SerialRead:Ring buffer 50%% free");
    }
    else if(FreeBytes > RX_BUFFER_25_PERCENT_FULL)
    {
        RCLCPP_ERROR_ONCE(node_->get_logger(), "[SerialApi] SerialRead:Ring buffer 15%% free");
    }
    else if(FreeBytes > RX_BUFFER_10_PERCENT_FULL)
    {
        RCLCPP_ERROR_ONCE(node_->get_logger(), "[SerialApi] SerialRead:Ring buffer 10%% free");
    }
    else
    {
        /*No action*/
    }

    return FreeBytes;
}

void SerialApi::ringBufferPush(uint8_t* chunk_buffer, const uint32_t bytes_from_os, const rclcpp::Time& arrival_timestamp_steady) 
{
    /*Check space (Atomic Load happens inside ringBufferFree)*/
    uint32_t FreeSpace = ringBufferFree();

    if (bytes_from_os <= FreeSpace) 
    {
        /* Load the HEAD (We own this, so 'relaxed' is fine) */
        uint32_t head = rx_head_.load(std::memory_order_relaxed);
        
        /* Calculate how much continuous space is available until the end of the buffer */
        uint32_t space_until_wrap = RX_BUFFER_SIZE - head;

        if (bytes_from_os <= space_until_wrap) 
        {
            /*No wrapping needed. Just one linear copy.*/
            std::memcpy(&rx_data_ring_buffer_[head], chunk_buffer, bytes_from_os);
            /*Fill in timestamp*/
            std::fill_n( &rx_timestamp_ring_buffer_[head], bytes_from_os, arrival_timestamp_steady);
            
            /*Update local head variable*/
            head += bytes_from_os;

            /*Handle the edge case where we fill exactly to the end*/
            if (head == RX_BUFFER_SIZE) head = 0;
        } 
        else 
        {
            /*Wrapping needed. Two copies.*/
            
            /*Copy Part A: From current head to the end of the buffer*/
            std::memcpy(&rx_data_ring_buffer_[head], chunk_buffer, space_until_wrap);
            std::fill_n( &rx_timestamp_ring_buffer_[head], space_until_wrap, arrival_timestamp_steady);
            
            /*Copy Part B: The remaining bytes to the start of the buffer*/
            uint32_t remaining_bytes = bytes_from_os - space_until_wrap;
            std::memcpy(&rx_data_ring_buffer_[0], &chunk_buffer[space_until_wrap], remaining_bytes);
            std::fill_n( &rx_timestamp_ring_buffer_[0], remaining_bytes, arrival_timestamp_steady);
            
            /*Update local head variable*/
            head = remaining_bytes;
        }

        /* Commit the new head position so Parser sees it */
        /* 'release' ensures the data writes above are visible before the index updates */
        rx_head_.store(head, std::memory_order_release); 
    }
    else 
    {
        /*Rate-limit this error log so it doesn't flood/freeze the CPU if overflow happens*/
        RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, 
                              "[SerialApi] Ring buffer overflow! Dropped %u bytes", bytes_from_os);
    }
}

/*To be called by Receiver only*/
void SerialApi::ringBufferPop(uint32_t toRead) 
{
    uint32_t current_tail = rx_tail_.load(std::memory_order_relaxed);

    /*Calculate bytes until end of buffer*/
    uint32_t bytes_until_wrap = RX_BUFFER_SIZE - current_tail;

    if (toRead <= bytes_until_wrap) 
    {
        /*Linear copy (No wrap)*/
        memcpy(&recvdMsg_.raw[0], &rx_data_ring_buffer_[current_tail], toRead);
        /*Get timestamp od last Msg byte*/
        recvd_msg_time_ = rx_timestamp_ring_buffer_[current_tail+toRead-1];

        rx_tail_.store((current_tail + toRead) % RX_BUFFER_SIZE, std::memory_order_release);
    } 
    else 
    {
        /*Wrapped copy (Part 1: Tail to End, Part 2: Start to Rest)*/
        memcpy(&recvdMsg_.raw[0], &rx_data_ring_buffer_[current_tail], bytes_until_wrap);
        
        uint32_t remaining = toRead - bytes_until_wrap;
        memcpy(&recvdMsg_.raw[bytes_until_wrap], &rx_data_ring_buffer_[0], remaining);
        /*Get timestamp od last Msg byte*/
        recvd_msg_time_ = rx_timestamp_ring_buffer_[remaining-1];
        
        rx_tail_.store(remaining, std::memory_order_release);
    }

    return;
}

uint8_t* SerialApi::ringBufferPeekPointer(uint32_t offset_from_tail)
{
    uint32_t current_tail = rx_tail_.load(std::memory_order_relaxed);
    return &rx_data_ring_buffer_[(current_tail+offset_from_tail)%RX_BUFFER_SIZE];
}

uint32_t SerialApi::ringBufferPeekUint32(uint32_t offset_from_tail) 
{
    uint32_t value = 0;
    uint32_t index = (rx_tail_.load(std::memory_order_relaxed)+offset_from_tail) % RX_BUFFER_SIZE; // Locate start byte
    
    // FAST PATH: Data is contiguous (No wrap)
    // We check if the 4 bytes fit before the end of the physical array
    if (index + 4 <= RX_BUFFER_SIZE) {
        memcpy(&value, &rx_data_ring_buffer_[index], 4); 
    } 
    // SLOW PATH: Data wraps around the end
    else 
    {
        // Reconstruct byte-by-byte
        uint8_t b0 = rx_data_ring_buffer_[index];
        uint8_t b1 = rx_data_ring_buffer_[(index + 1) % RX_BUFFER_SIZE];
        uint8_t b2 = rx_data_ring_buffer_[(index + 2) % RX_BUFFER_SIZE];
        uint8_t b3 = rx_data_ring_buffer_[(index + 3) % RX_BUFFER_SIZE];

        // Combine (Little Endian)
        value = (uint32_t)b0 | 
               ((uint32_t)b1 << 8) | 
               ((uint32_t)b2 << 16) | 
               ((uint32_t)b3 << 24);
    }
    
    return value;
}

/*Residue check of the frame at the tail (total_len bytes including its CRC, possibly split by the ring wrap - the CRC
  itself may straddle the wrap). True if the CRC is valid*/
bool SerialApi::ringBufferCheckCRC(uint32_t total_len) 
{
  // 1. Get Start Index and Pointers
  uint32_t tail = rx_tail_.load(std::memory_order_relaxed);
  
  umsg_crc_t crc = static_cast<umsg_crc_t>(UMSG_CRC_INIT);
  
  uint32_t chunk1_len;

  // set chunk 1
  if (tail + total_len <= RX_BUFFER_SIZE) 
  {
    chunk1_len = total_len;
  }
  else
  {
    chunk1_len = RX_BUFFER_SIZE-tail;
  }

  // Process the First Chunk, started from UMSG_CRC_INIT
  crc = umsg_calcCRC_split(&rx_data_ring_buffer_[tail], chunk1_len, crc);

  // Process the Wrap-Around Chunk (If needed)
  if (total_len > chunk1_len) 
  {
    uint32_t chunk2_len = total_len - chunk1_len;
    //Pass the 'crc' result from Step 1 as the 'remainder' input here
    crc = umsg_calcCRC_split((&rx_data_ring_buffer_[0]), chunk2_len, crc);
  }

  /*CRC appended MSB first -> the CRC over data + CRC is 0*/
  return (0U == crc);
}

void SerialApi::ringBufferRemove(uint32_t bytes_to_remove)
{
  uint32_t new_tail = (rx_tail_.load(std::memory_order_relaxed)+bytes_to_remove)%RX_BUFFER_SIZE;
  rx_tail_.store(new_tail, std::memory_order_release);
}

void SerialApi::pushMsgToInternalQueue()
{
    //RCLCPP_INFO(node_->get_logger(),"[SerialApi] packet class %d packet type %d", recvdMsg_.s.msg_class, recvdMsg_.s.msg_type);
    //  RCLCPP_INFO(node_->get_logger(),"[SerialApi] packet Receive");
    if (recvdMsg_.s.msg_class == UMSG_STATE && recvdMsg_.s.msg_type == STATE_HEARTBEAT_RESPONSE)
    {
        /*Declare response structure*/
        umsg_state_HeartbeatResponse_t heartbeat_response;
        /*Deserialize HEARTBEAT request*/
        bool bSuccess = umsg_state_HeartbeatResponse_deserialize(&heartbeat_response, recvdMsg_.s.payload, recvdMsg_.s.len - UMSG_HEADER_SIZE- UMSG_CRC_SIZE);
        
        if(true == bSuccess)
        {
            //rclcpp::Time current_packet_arrival_time = steady_clock_.now();

            calculateDelay(heartbeat_response, recvd_msg_time_);
        }
        else 
        {
            // Drop the message - deserialization failed, due to incorrect payload length
            RCLCPP_ERROR(node_->get_logger(),"[SerialApi] Deserialization of heart beat failed");
        }

        
    }
    else if (recvdMsg_.s.msg_class == UMSG_STATE && recvdMsg_.s.msg_type == STATE_HEARTBEAT_REQUEST)
    {
        RCLCPP_ERROR(node_->get_logger(),"[SerialApi] Echo read");
    }
    else if (recvdMsg_.s.msg_class == UMSG_DEBUG && recvdMsg_.s.msg_type == DEBUG_LINK_STATS)
    {
        /*Link accounting is handled here next to the TX byte counter - not forwarded to hw_api*/
        umsg_debug_LinkStats_t link_stats;
        if (umsg_debug_LinkStats_deserialize(&link_stats, recvdMsg_.s.payload, recvdMsg_.s.len - UMSG_HEADER_SIZE - UMSG_CRC_SIZE))
        {
            handleLinkStats(link_stats);
        }
        else
        {
            RCLCPP_ERROR(node_->get_logger(),"[SerialApi] Deserialization of LinkStats failed");
        }
    }
    else
    {
        /*Push message into queue - size check and push under the queue mutex, semaphore released after the message is
          in the queue so the consumer never pops an empty queue*/
        bool pushed = false;
        {
            std::scoped_lock lock(outQ_mutex_);
            if (outQ_.size() < static_cast<size_t>(max_packets_in_q))
            {
                outQ_.push(recvdMsg_);
                pushed = true;
            }
        }

        if (pushed)
        {
            q_lock_->release();
        }
        else
        {
            RCLCPP_ERROR_THROTTLE(node_->get_logger(), steady_clock_, 1000, "[SerialApi] queue is full");
        }
    }
}

void SerialApi::Parser()
{
    RCLCPP_INFO_ONCE(node_->get_logger(), "[SerialApi]: Receiver Active spinning");
        
    while (rclcpp::ok())
    {
        /*Disconnect handling requested by SerialRead - applied here, this thread owns rx_tail_ and the sync/LinkStats state*/
        if (link_reset_request_.load())
        {
            applyLinkReset();
            continue;
        }

        {
            std::unique_lock<std::mutex> lock(cv_mutex_);

            /*Predicate wait - the condition is re-checked under the lock, so a notification sent between the check and
              the wait is not lost (SerialRead takes cv_mutex_ before notifying). Timeout lets the thread see !rclcpp::ok()*/
            if (!cv_.wait_for(lock, PARSER_WAIT_TIMEOUT, [this] { return (ringBufferFull() > UMSG_HEADER_SIZE) || link_reset_request_.load(); }))
            {
                continue;
            }
        }

        if (link_reset_request_.load())
        {
            continue;
        }

        uint8_t* pRingBuf = ringBufferPeekPointer(0);

        if(*pRingBuf == 'M')
        {
            pRingBuf = ringBufferPeekPointer(1);
            if(*pRingBuf == 'R')
            {
                uint32_t len = ringBufferPeekUint32(4);

                if ((len < UMSG_HEADER_SIZE + UMSG_CRC_SIZE) || (len > UMSG_HEADER_SIZE + UMSG_MAX_PAYLOAD_SIZE + UMSG_CRC_SIZE))
                {
                    /*Invalid length - remove data and start again*/
                    ringBufferRemove(2);
                    continue;
                }

                bool whole_msg_available = false;
                {
                    std::unique_lock<std::mutex> lock(cv_mutex_);
                    whole_msg_available = cv_.wait_for(lock, PARSER_WAIT_TIMEOUT, [this, len] { return (ringBufferFull() >= len) || link_reset_request_.load(); });
                }

                if (!whole_msg_available || link_reset_request_.load())
                {
                    /*Nothing consumed yet - the header stays at the tail and is parsed again on the next pass*/
                    continue;
                }

                if (ringBufferCheckCRC(len))
                {
                    /*Valid CRC - copy message and remove it from ring buffer*/
                    ringBufferPop(len);
                    pushMsgToInternalQueue();
                }
                else
                {
                    ringBufferRemove(2);
                }
            }
            else
            {
                ringBufferRemove(1);
            }
        }
        else
        {
            ringBufferRemove(1);
        }
    }
    return;
}

void SerialApi::SerialRead()
{
    /*Temporary buffer for reading from OS*/
    static constexpr uint32_t CHUNK_BUFFER_SIZE = 1024;
    uint8_t chunk_buffer[CHUNK_BUFFER_SIZE];

    RCLCPP_INFO_ONCE(node_->get_logger(), "[SerialApi]: SerialRead Active spinning");
    
    /*Flush data received on the serial port*/
    // TCIFLUSH: Flushes data received but not read
    // TCOFLUSH: Flushes data written but not transmitted
    // TCIOFLUSH: Flushes both
    //tcflush(ser_.serial_port_fd_, TCIFLUSH);

    //uint32_t n = 1;

    while(rclcpp::ok())
    {
        /*Port closed (FCU reset / not plugged in yet) - reopen periodically*/
        if (!port_connected_.load())
        {
            if (!tryReconnect())
            {
                std::this_thread::sleep_for(RECONNECT_PERIOD);
            }
            continue;
        }

        /*Blocking read*/
        const int32_t read_result = ser_.readSerial(chunk_buffer, CHUNK_BUFFER_SIZE);
        auto arrival_time = steady_clock_.now();

        if (0 > read_result)
        {
            handleDisconnect();
            continue;
        }

        const uint32_t bytes_from_os = static_cast<uint32_t>(read_result);

        if(0 < bytes_from_os)
        {
            ringBufferPush(chunk_buffer, bytes_from_os, arrival_time);
            bytes_received_ += bytes_from_os;
            //if(bytes_received_%2 == 0)
            //{
            //    RCLCPP_INFO(node_->get_logger(), "[SerialApi] SerialRead: bytes_received_: %u", bytes_received_);
            //} 

            /*Notify the parser - take the mutex first (empty critical section): the Parser is then either before its
              predicate check (sees the new head) or already waiting (gets the notification), no lost wake-up*/
            {
                std::lock_guard<std::mutex> lock(cv_mutex_);
            }
            cv_.notify_one();
        }
        /*0 = interrupted read (EINTR/EAGAIN) - read again*/
    }
}

void SerialApi::handleDisconnect()
{
    RCLCPP_ERROR(node_->get_logger(), "[SerialApi] FCU disconnected from %s (errno %d) - reconnecting every %ld ms",
                 dev_.c_str(), ser_.last_errno_, static_cast<long>(RECONNECT_PERIOD.count()));

    /*Stop the sensor stream immediately (hitl_binder checks isSynced) - the FCU clock restarts after a reboot, data stamped
      with the old offset would be rejected by its plausibility gate anyway*/
    offset_initialized_.store(false);

    /*Close the port - waits for a write in progress, the TX thread then drops data until the reconnect*/
    {
        std::scoped_lock port_lock(port_mutex_);
        port_connected_.store(false);
        ser_.disconnect();
    }

    /*Queued TX data belongs to the old session*/
    {
        std::scoped_lock tx_lock(tx_serial_mutex_);
        tx_queue_.clear();
    }

    /*RX flush, sync and LinkStats reset - applied by the Parser thread before the port is reopened*/
    link_reset_request_.store(true);
    {
        std::lock_guard<std::mutex> lock(cv_mutex_);
    }
    cv_.notify_one();
}

bool SerialApi::tryReconnect()
{
    /*Reopen only after the Parser applied the reset - otherwise its RX flush could discard data of the new session*/
    if (link_reset_request_.load())
    {
        return false;
    }

    std::scoped_lock port_lock(port_mutex_);

    if (!ser_.connect(dev_, baudrate_, false))
    {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), steady_clock_, 5000, "[SerialApi] Waiting for FCU on %s (errno %d)", dev_.c_str(), ser_.last_errno_);
        return false;
    }

    port_connected_.store(true);
    RCLCPP_INFO(node_->get_logger(), "[SerialApi] Reconnected to %s - waiting for time sync", dev_.c_str());
    return true;
}

void SerialApi::applyLinkReset()
{
    /*Drop the remainder of the old session (a frame cut by the disconnect) - consumer side, tail := head*/
    rx_tail_.store(rx_head_.load(std::memory_order_acquire), std::memory_order_release);

    /*Time sync restarts from scratch - the first lucky heartbeat sets the offset directly*/
    offset_initialized_.store(false);
    rtt_buffer_.clear();
    historical_min_rtt_ = 9999.0;
    offset_jump_pending_ = false;

    /*LinkStats - new baseline on the first report of the new session*/
    {
        std::scoped_lock lock(link_mutex_);
        link_tx_marks_.fill(LinkTxMark{});
    }
    link_baseline_valid_ = false;

    link_reset_request_.store(false);
    RCLCPP_INFO(node_->get_logger(), "[SerialApi] Link state reset (RX flushed, time sync and LinkStats restarted)");
}
