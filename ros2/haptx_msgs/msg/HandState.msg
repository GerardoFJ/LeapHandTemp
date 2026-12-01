# One HaptX glove's hand, one message per frame of ik_stream / ik_stream_feedback.

std_msgs/Header header         # stamp: when haptx_bridge received the frame
string side                    # left or right
uint32 seq                     # frame counter of the glove program
uint32 glove_time_ms           # [ms] since the glove program started

FingerState[5] fingers         # thumb, index, middle, ring, pinky
