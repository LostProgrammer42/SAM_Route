// dump_rules: loads layout.conf (+ optional prs2net.conf) and prints what Rules understood.
// Not part of the router. Use it to check a new PDK's conf file before routing with it.
//   g++ -std=c++17 Tools/dump_rules.cpp -I Header_Files -o dump_rules
//   ./dump_rules layout.conf [prs2net.conf]
#include "Rules.hpp"
int main(int argc, char** argv) {
    if (argc < 2) { std::cerr << "usage: dump_rules layout.conf [prs2net.conf]\n"; return 1; }
    Rules r; std::string err;
    if (!r.load(argv[1], argc > 2 ? argv[2] : "", err)) { std::cerr << "error: " << err << "\n"; return 1; }
    r.print(std::cout);
    return 0;
}
