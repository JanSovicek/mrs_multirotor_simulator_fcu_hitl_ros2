#Remove old definitions
rm -r umsg/umsg_lib

# Generate umsg_lib based on the message definitions - one definition set for all modes, --mode hitl selects the HITL
# log/transmit/receive flags
python3 umsg/umsg/umsg_gen/umsg_gen/umsg_gen.py -d umsg/umsg_def/msg_defs -o umsg/umsg_lib -l -r --mode hitl
