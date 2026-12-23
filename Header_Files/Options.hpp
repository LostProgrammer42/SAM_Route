// Command-line options of the router (Stavan Mehta, Affaan Fakih).
//
//   ./Route -i cell.rect [-o folder_or_file.rect] [-c confdir] [-T tech] [-l layers]
//   ./Route -i some_folder ...            (every .rect in the folder, one after the other)
//   ./Route cell.rect [layers]            (old form, still works)
//
// How you'd explain it: "parseOptions turns the argument list into one plain struct; main then only
// reads that struct. Nothing else in the tool looks at argv."
#pragma once
#include <string>
#include <iostream>
#include <filesystem>
#include <fstream>
#include <vector>
#include <algorithm>
#include <cstdlib>
using namespace std;

struct Options {
    string input;                    // -i : the unrouted .rect, a path or just a cell name
    string output;                   // -o : a folder (file name = cell name) or a file ending in .rect
    string confDir;                  // -c : folder holding layout.conf / prs2net.conf (wins over the others)
    string tech = "sky130l";         // -T : technology name, used to find $ACT_HOME/conf/<tech>/
    string layers;                   // -l : comma list of layers to route, for example polysilicon,m2
    bool picture = false;            // -p : also write a PDF picture next to the routed cell
    bool help = false;
};

inline void printUsage(ostream& os) {
    os << "Usage: Route -i <cell|folder> [-o <folder|file.rect>] [-c <confdir>] [-T <tech>] [-l <layers>] [-p]\n"
       << "       Route <file.rect> [layers]            (old form)\n"
       << "  -i  unrouted cell: a file, or a cell name looked up in rect_outinitdir of prs2net.conf,\n"
       << "      or a folder: then every .rect in it is routed (-o must then be a folder)\n"
       << "  -o  output folder (default Output_Rects/, file is <cell>.rect) or a file name ending in .rect\n"
       << "  -c  folder with layout.conf and prs2net.conf; default: the current folder, then $ACT_HOME/conf/<tech>/\n"
       << "  -T  technology name (default sky130l)\n"
       << "  -l  layers to route, comma separated, as named in layout.conf (default polysilicon)\n"
       << "  -p  also write <cell>.pdf (a picture of the routed cell) next to the routed .rect; needs python3 + matplotlib\n"
       << "  -h  this text\n";
}

// Returns false (after printing why) when the arguments cannot be used.
inline bool parseOptions(int argc, char** argv, Options& o) {
    vector<string> positional;
    for (int i = 1; i < argc; ++i) {
        string a = argv[i];
        auto value = [&](string& into) {
            if (i + 1 >= argc) { cerr << "Error: " << a << " needs a value\n"; return false; }
            into = argv[++i]; return true;
        };
        if (a == "-h" || a == "--help") o.help = true;
        else if (a == "-p") o.picture = true;
        else if (a == "-i") { if (!value(o.input)) return false; }
        else if (a == "-o") { if (!value(o.output)) return false; }
        else if (a == "-c") { if (!value(o.confDir)) return false; }
        else if (a == "-T") { if (!value(o.tech)) return false; }
        else if (a == "-l") { if (!value(o.layers)) return false; }
        else if (a.size() > 1 && a[0] == '-') { cerr << "Error: unknown option " << a << "\n"; return false; }
        else positional.push_back(a);
    }
    // old form: first word is the cell, second the layers
    if (positional.size() > 2) { cerr << "Error: too many arguments\n"; return false; }
    if (!positional.empty() && o.input.empty()) o.input = positional[0];
    if (positional.size() > 1 && o.layers.empty()) o.layers = positional[1];
    if (!o.help && o.input.empty()) { cerr << "Error: no input cell given (-i)\n"; return false; }
    return true;
}

// The file to read. A path that exists is used as it is; otherwise the name is looked for in the folder
// ACT writes unrouted cells to (rect_outinitdir in prs2net.conf), with ".rect" added if missing.
inline string resolveInput(const string& given, const string& actTodoDir) {
    if (filesystem::exists(given)) return given;
    string name = given;
    if (filesystem::path(name).extension() != ".rect") name += ".rect";
    if (!actTodoDir.empty() && filesystem::exists(filesystem::path(actTodoDir) / name))
        return (filesystem::path(actTodoDir) / name).string();
    return given;                      // let the loader report that it is missing
}

// Quote one word for the shell (single quotes, a quote inside becomes '\'').
inline string shellQuote(const string& w) {
    string q = "'";
    for (char c : w) q += (c == '\'') ? string("'\\''") : string(1, c);
    return q + "'";
}

// A folder was given as input: route every .rect in it (sorted by name), one run of this program per cell,
// with the same options. A fresh run per cell keeps cells from sharing any state.
// Returns 0 when every cell was routed, 1 otherwise.
inline int routeFolder(const char* program, const Options& o, const string& folder) {
    if (filesystem::path(o.output).extension() == ".rect") {
        cerr << "Error: the input is a folder, so -o must be a folder too (not " << o.output << ")\n";
        return 1;
    }
    vector<string> cells;
    for (auto& e : filesystem::directory_iterator(folder))
        if (e.is_regular_file() && e.path().extension() == ".rect") cells.push_back(e.path().string());
    sort(cells.begin(), cells.end());
    if (cells.empty()) { cerr << "Error: no .rect files in " << folder << "\n"; return 1; }
    int failed = 0;
    for (const string& cell : cells) {
        string cmd = shellQuote(program) + " -i " + shellQuote(cell) + " -T " + shellQuote(o.tech);
        if (!o.output.empty())  cmd += " -o " + shellQuote(o.output);
        if (!o.confDir.empty()) cmd += " -c " + shellQuote(o.confDir);
        if (!o.layers.empty())  cmd += " -l " + shellQuote(o.layers);
        if (o.picture)          cmd += " -p";
        if (system(cmd.c_str()) != 0) { cerr << "FAILED: " << cell << "\n"; ++failed; }
    }
    cerr << "Folder " << folder << ": " << cells.size() - failed << " of " << cells.size() << " cells routed\n";
    return failed ? 1 : 0;
}

// Draws the routed cell as a PDF next to the routed .rect (same name, .pdf) by running Visualize_Tiles.py,
// which sits next to the program. A missing python or matplotlib only costs the picture, not the routing.
inline void writePicture(const char* program, const string& routedRect) {
    filesystem::path script = filesystem::path(program).parent_path() / "Visualize_Tiles.py";
    if (!filesystem::exists(script)) script = "Visualize_Tiles.py";
    string pdf = filesystem::path(routedRect).replace_extension(".pdf").string();
    string cmd = "python3 " + shellQuote(script.string()) + " " + shellQuote(pdf) + " > /dev/null 2>&1";
    if (system(cmd.c_str()) != 0) cerr << "Warning: could not draw " << pdf << " (python3 with matplotlib needed)\n";
}

// The file to write. -o ending in .rect is used as given; anything else is a folder. The folder is created.
inline string resolveOutput(const string& given, const string& inputFile) {
    string dir = "Output_Rects", file = filesystem::path(inputFile).stem().string() + ".rect";
    if (!given.empty()) {
        filesystem::path p(given);
        if (p.extension() == ".rect") { dir = p.parent_path().string(); file = p.filename().string(); }
        else dir = given;
    }
    if (!dir.empty()) filesystem::create_directories(dir);
    return dir.empty() ? file : (filesystem::path(dir) / file).string();
}

// A second chance for cells whose pins came out badly. Normally the pins are made after the routing, and that is what runs first.
// If one of those pins needed a long poly bridge (the room next to its gate was used up by the wires), the cell is run again with
// the pins planned BEFORE the routing, and the better of the two is kept: fewest unrouted nets, then fewest pads / pins missing,
// then the smaller total detour, then the shorter wire. Cells with no long pin bridge run once, as before.
// SAM_ONE_TRY=1 runs a single try, SAM_EARLY_PINS=1 plans the pins before the routing.
struct TryResult { bool ok = false; long unrouted = 0, missing = 0, detour = 0, len = 0, maxpin = 0; string log; filesystem::path rect; };

inline TryResult runOneTry(const char* program, const Options& o, const string& cell, const filesystem::path& dir, const string& env) {
    TryResult r;
    filesystem::create_directories(dir);
    string dbg = getenv("SAM_DEBUG") ? string(getenv("SAM_DEBUG")) + ",summary" : "summary";
    string cmd = "SAM_ONE_TRY=1 SAM_DEBUG=" + dbg + " " + env + " " + shellQuote(program) + " -i " + shellQuote(cell) + " -T " + shellQuote(o.tech)
               + " -o " + shellQuote(dir.string());
    if (!o.confDir.empty()) cmd += " -c " + shellQuote(o.confDir);
    if (!o.layers.empty())  cmd += " -l " + shellQuote(o.layers);
    if (o.picture)          cmd += " -p";
    FILE* pipe = popen((cmd + " 2>&1").c_str(), "r");
    if (!pipe) return r;
    char buf[4096];
    while (fgets(buf, sizeof buf, pipe)) r.log += buf;
    r.ok = pclose(pipe) == 0;
    size_t at = r.log.find("STATS cell=");
    if (at == string::npos) { r.ok = false; return r; }
    string line = r.log.substr(at, r.log.find('\n', at) - at);
    auto number = [&](const string& key, size_t from = 0) { size_t k = line.find(key, from); return k == string::npos ? -1L : atol(line.c_str() + k + key.size()); };
    r.unrouted = number("unrouted="); r.detour = number("detour=");
    long lp = number("len(poly/li/m1)="), l1 = 0, l2 = 0;
    size_t k = line.find("len(poly/li/m1)="); if (k != string::npos) { sscanf(line.c_str() + k, "len(poly/li/m1)=%ld/%ld/%ld", &lp, &l1, &l2); }
    r.len = lp + l1 + l2;
    r.missing = number("missing="); r.maxpin = number("maxpin=");
    for (auto& e : filesystem::directory_iterator(dir)) if (e.path().extension() == ".rect") r.rect = e.path();
    return r;
}

inline int routeWithSecondChance(const char* program, const Options& o, const string& cell, const string& outputFile) {
    filesystem::path tmp = filesystem::path(outputFile).parent_path() / (".tries_" + filesystem::path(outputFile).stem().string());
    const long longPin = 40;                                   // a pin that added more poly than this had no room near its gate
    TryResult a = runOneTry(program, o, cell, tmp / "first", "");
    if (!a.ok) { cerr << "FAILED: " << cell << "\n" << a.log; filesystem::remove_all(tmp); return 1; }
    TryResult b;
    if (a.maxpin > longPin) b = runOneTry(program, o, cell, tmp / "second", "SAM_EARLY_PINS=1");
    auto key = [](const TryResult& r) { return tuple<long,long,long,long>(r.unrouted, r.missing, r.detour, r.len); };
    const TryResult* best = (b.ok && key(b) < key(a)) ? &b : &a;       // a tie keeps the first try
    cout << best->log;
    if (b.ok) cout << "try: pins " << (best == &b ? "before" : "after") << " the routing kept (unrouted " << a.unrouted << "/" << b.unrouted << ", missing " << a.missing << "/" << b.missing
                   << ", detour " << a.detour << "/" << b.detour << ", after/before)\n";
    filesystem::copy_file(best->rect, outputFile, filesystem::copy_options::overwrite_existing);
    filesystem::path pdf = best->rect; pdf.replace_extension(".pdf");
    if (filesystem::exists(pdf)) filesystem::copy_file(pdf, filesystem::path(outputFile).replace_extension(".pdf"), filesystem::copy_options::overwrite_existing);
    filesystem::remove_all(tmp);
    return 0;
}
