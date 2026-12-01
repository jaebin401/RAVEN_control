#include "raven_control/config/position_setup.hpp"
#include "raven_control/config/raven_main_config.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <unistd.h>
using namespace raven_control;
int main()
{
    char pattern[]="/tmp/raven-position-config-XXXXXX";const int fd=::mkstemp(pattern);
    if(fd<0)return 1;::close(fd);
    config::MotorRuntimeConfig motors;safety::JointLimiterMap limits;config::FloatSetup floating;
    bool failed=false;
    for(const char* blocks:{"", "position: []\nstand: []\n", "position: 1\nstand: 2\n",
         "position: {}\nstand: {geometry_source: simulation}\n"}) {
        {std::ofstream out(pattern);out<<blocks;}
        const auto setup=config::preparePosition(pattern,motors,limits,floating);
        bool record=false,source=false,power=false;
        for(const auto& reason:setup.reasons) {
            record|=reason.find("measurement_record")!=std::string::npos;
            source|=reason.find("geometry_source must be measured")!=std::string::npos;
            power|=reason.find("power_confirmed")!=std::string::npos;
        }
        const bool simulation=std::string(blocks).find("simulation")!=std::string::npos;
        const bool want_source=!(RAVEN_EXPECT_SIMULATION && simulation);
        if(setup.available() || !record || source!=want_source || !power) {
            failed=true;for(const auto& reason:setup.reasons)std::cerr<<reason<<'\n';
        }
    }
    std::cout<<"P3-C1 malformed blocks, all reasons, "<<(RAVEN_EXPECT_SIMULATION ? "simulation-only parser" : "production rejects simulation")<<'\n';
    return failed ? 1 : 0;
}
