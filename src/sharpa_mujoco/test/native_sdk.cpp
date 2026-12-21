// Compile/link probe only. No device discovery or hardware commands.
#include <SharpaWaveSDK.h>

#include "../src/policy.hpp"
template bool control_tick<sharpa::SharpaWave>(sharpa::SharpaWave&, double);
int main() { return 0; }
