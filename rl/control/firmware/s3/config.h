// SPDX-License-Identifier: GPL-3.0-only
// Settings of the MG996R robot, for both of its boards. The password needs at least 8 characters. Give a
// second robot in the same house another name.
#pragma once
#define ROBOT_NAME "Sarama"
#define ROBOT_PASSWORD "first-step"
// 1: the battery hangs on IO1 through 39k over 10k, as on the release's Main board. 0: on the bench
// without that divider. The robot then cannot warn you when the battery runs down.
#define MEASURE_BATTERY 1
// 1: the LiFe battery, two cells, 6.6 V, straight to the servos. 0: three LiPo cells and a 6 V converter.
// A LiPo battery without a converter destroys the servos.
#define BATTERY_LIFE 1
// Measure the battery's plug with a multimeter and divide by the voltage the app shows. Write the result here.
#define BATTERY_SCALE 1.000f
