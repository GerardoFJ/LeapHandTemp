# One finger of a HaptX glove, from the HaptX hand IK.

string name                    # thumb, index, middle, ring or pinky

bool has_angles                # false: the IK had no angles for this finger in this frame
float32 mcp                    # flexion of joint 1 [rad]
float32 pip                    # flexion of joint 2 [rad]
float32 dip                    # flexion of joint 3 [rad]
float32 adduction              # side swing [rad]

bool has_orientations          # false: no joint orientations in this frame
geometry_msgs/Quaternion[3] orientations   # local rotation of joint 1, 2, 3
