# Fingertip forces to render on one HaptX glove (ik_stream_feedback): the
# fingertip tactors rise with the force, and a finger's brake engages on a
# hard press. Publish continuously: without a message for feedback.timeout_ms
# (300 ms by default) the glove releases everything.

std_msgs/Header header
float32[5] force               # [N] thumb, index, middle, ring, pinky; 0 = no contact
