#include "common/debug_angle_report.hpp"
#include <iostream>

int main(int argc,char **argv)
{
    if (argc!=2) {
        std::cerr << "Usage: angle-report /path/to/data.csv\n"
                  << "Creates plot.html beside the CSV; no server or network required.\n";
        return 2;
    }
    try {
        const auto report=debug_angle_plot::write_angle_report(std::filesystem::absolute(argv[1]));
        std::cout << "Offline chart saved: " << report << '\n';
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "Cannot create offline chart: " << error.what() << '\n';
        return 1;
    }
}
