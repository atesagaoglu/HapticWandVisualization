#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <cmath>

#define NUM_JOINTS 6
#define NUM_WORLD 5

// Forward kinematics function
// theta: array of 6 joint angles in radians
// worldCoordinates: output array of 5 elements (x, y, z, roll, pitch)
void ForwardKinematics(double* theta, double* worldCoordinates);

#endif // KINEMATICS_H
