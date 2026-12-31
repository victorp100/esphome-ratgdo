// Drives the board of test_secplus2_warning_close.py; it needs nothing more than firmware.h has
#include "firmware.h"
extern "C" void stop_door() { hub->door_stop(); }
