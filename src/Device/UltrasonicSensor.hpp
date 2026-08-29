#include <libcpp/spike/UltrasonicSensor.h>
#include <cstdint>

namespace kait {
class UltrasonicSensor {
public:
    UltrasonicSensor();
    int32_t getDistance();
private:
    spikeapi::UltrasonicSensor ultraSonicSensor_;
};    
}
