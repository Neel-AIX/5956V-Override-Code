#pragma once



#include <cmath>
#include "v5.h"
#include "v5_vcs.h"
#include "math.h"
#include <math.h>
#include <cmath>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <vector>
using std::vector;

#include "v5.h"
#include "v5_vcs.h"
#include "robot-config.h"
#include "util.h"
#include "PID.h"
#include "Odom.h"





#define waitUntil(condition)                                                   \
  do {                                                                         \
    wait(5, msec);                                                             \
  } while (!(condition))

#define repeat(iterations)                                                     \
  for (int iterator = 0; iterator < iterations; iterator++)