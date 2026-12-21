// Conf.hpp
// Reads ACT-style .conf files (layout.conf, prs2net.conf, ...) into a flat lookup table.
// Knows nothing about routing or about any particular PDK. Depends only on the standard library.
//
// File format it understands:
//     begin <name> ... end        blocks, may nest
//     <type> <key> <value...>     one setting per line, e.g.  int width 3  or  string_table types "svt" "x"
//     # comment                   to end of line (a # inside "quotes" is kept)
//     trailing backslash          continues the setting on the next line
//
// Every setting is stored under its full dotted path, e.g. "materials.metal.LI.width".
// A setting always holds a list of values; scalar settings just have one entry.
#pragma once
#include <bits/stdc++.h>
using namespace std;

class ConfFile {
public:
    // Reads one file and adds its settings. Returns false if the file cannot be opened.
    // Calling it twice merges both files; later settings win.
    bool load(const std::string& filename) {
        std::ifstream fin(filename);
        if (!fin) return false;
        std::vector<std::string> blockStack;
        std::string line;
        while (readLogicalLine(fin, line)) {
            std::vector<std::string> tok = tokenize(line);
            if (tok.empty()) continue;
            if (tok[0] == "begin" && tok.size() >= 2) {
                blockStack.push_back(tok[1]);
            } else if (tok[0] == "end") {
                if (!blockStack.empty()) blockStack.pop_back();
            } else if (tok.size() >= 2) {
                // tok[0] = type (int, string, ...), tok[1] = key, the rest = values
                values_[joinPath(blockStack, tok[1])] =
                    std::vector<std::string>(tok.begin() + 2, tok.end());
            }
        }
        return true;
    }

    bool has(const std::string& path) const { touched_.insert(path); return values_.count(path) > 0; }

    // First value of a setting, or the default when the setting is missing.
    long getInt(const std::string& path, long def) const {
        touched_.insert(path);
        auto it = values_.find(path);
        if (it == values_.end() || it->second.empty()) return def;
        try { return std::stol(it->second[0]); } catch (...) { return def; }
    }
    double getReal(const std::string& path, double def) const {
        touched_.insert(path);
        auto it = values_.find(path);
        if (it == values_.end() || it->second.empty()) return def;
        try { return std::stod(it->second[0]); } catch (...) { return def; }
    }
    std::string getStr(const std::string& path, const std::string& def = "") const {
        touched_.insert(path);
        auto it = values_.find(path);
        if (it == values_.end() || it->second.empty()) return def;
        return it->second[0];
    }
    // All values of a table setting (empty list if missing).
    std::vector<std::string> getList(const std::string& path) const {
        touched_.insert(path);
        auto it = values_.find(path);
        return it == values_.end() ? std::vector<std::string>{} : it->second;
    }

    // Every path in the file, sorted. Used by the dump tool and for "did we miss a rule?" checks.
    std::vector<std::string> allPaths() const {
        std::vector<std::string> out;
        for (auto& kv : values_) out.push_back(kv.first);
        std::sort(out.begin(), out.end());
        return out;
    }

    // Settings that were in the file but that nobody asked for. If a rule we never modelled sits in
    // the conf file, it shows up here instead of being silently ignored.
    std::vector<std::string> unreadPaths() const {
        std::vector<std::string> out;
        for (auto& kv : values_) if (!touched_.count(kv.first)) out.push_back(kv.first);
        return out;
    }

private:
    std::map<std::string, std::vector<std::string>> values_;
    mutable std::set<std::string> touched_;     // paths that getInt/getStr/... have looked at

    static std::string joinPath(const std::vector<std::string>& blocks, const std::string& key) {
        std::string p;
        for (auto& b : blocks) p += b + ".";
        return p + key;
    }

    // Reads one line, drops the comment, and glues continuation lines together.
    static bool readLogicalLine(std::istream& in, std::string& out) {
        out.clear();
        std::string raw;
        bool got = false;
        while (std::getline(in, raw)) {
            got = true;
            raw = stripComment(raw);
            while (!raw.empty() && isspace((unsigned char)raw.back())) raw.pop_back();
            if (!raw.empty() && raw.back() == '\\') {      // continues on the next line
                raw.pop_back();
                out += raw + " ";
                continue;
            }
            out += raw;
            return true;
        }
        return got && !out.empty();
    }

    // Removes everything from the first '#' that is not inside double quotes.
    static std::string stripComment(const std::string& s) {
        bool inQuote = false;
        for (size_t i = 0; i < s.size(); i++) {
            if (s[i] == '"') inQuote = !inQuote;
            else if (s[i] == '#' && !inQuote) return s.substr(0, i);
        }
        return s;
    }

    // Splits on spaces; a "quoted string" is one token (quotes removed).
    static std::vector<std::string> tokenize(const std::string& s) {
        std::vector<std::string> out;
        size_t i = 0;
        while (i < s.size()) {
            while (i < s.size() && isspace((unsigned char)s[i])) i++;
            if (i >= s.size()) break;
            std::string t;
            if (s[i] == '"') {
                i++;
                while (i < s.size() && s[i] != '"') t += s[i++];
                i++;                                        // closing quote
            } else {
                while (i < s.size() && !isspace((unsigned char)s[i])) t += s[i++];
            }
            out.push_back(t);
        }
        return out;
    }
};

// Finds a conf file by name. Order: the folder given with -c, the folder you run from, then $ACT_HOME/conf/<tech>/.
// Returns "" if it is in none of them.
inline std::string findConf(const std::string& filename, const std::string& tech, const std::string& confDir = "") {
    if (!confDir.empty()) {
        std::string p = confDir + "/" + filename;
        if (std::ifstream(p)) return p;
    }
    if (std::ifstream(filename)) return filename;
    if (const char* home = std::getenv("ACT_HOME")) {
        std::string p = std::string(home) + "/conf/" + tech + "/" + filename;
        if (std::ifstream(p)) return p;
    }
    return "";
}
