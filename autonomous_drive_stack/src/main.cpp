#include <iostream>
#include <ouster/core/lidar_config.h>
#include <ouster/core/types.h>
#include <ouster/sensor/client.h>
namespace sdk = ouster::sdk;
namespace core = ouster::sdk::core;
namespace sensor = ouster::sdk::sensor;
int main() {
    core::LidarConfig config = sensor::get_config(SENSOR_HOSTNAME);
    std::cerr << "Sensor config of " << SENSOR_HOSTNAME << ":\n" << core::to_string(config) << std::endl;

}
