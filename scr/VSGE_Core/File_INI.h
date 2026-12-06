#ifndef FILE_INI_H
#include "BasicHeaders.h"
namespace IniFile {
    template <typename T> bool Convert(const std::string& s, T& out) {
        std::istringstream iss(s);
        iss >> out;
        return !iss.fail();
    }
    template<> bool Convert<std::string>(const std::string& s, std::string& out) {
        out = s; return true;
    }
    template<> bool Convert<bool>(const std::string& s, bool& out) {
        std::string lower = s;
        for (char& c : lower)
            c = (char)::tolower(c);
        if (lower == "true" || lower == "1") {
            out = true; return true;
        }
        if (lower == "false" || lower == "0") {
            out = false; return true;
        }
        return false;
    }
    template<typename T> std::string Convert(const T& val) {
        std::ostringstream oss{};
        oss << val;
        return oss.str();
    }
    template<> std::string Convert<std::string>(const std::string& val) { return val; }
    template<> std::string Convert<bool>(const bool& val) {
        return val ? "true" : "false";
    }
    static std::string Trim(const std::string& str) {
        size_t fst = str.find_first_not_of(" \t\r\n");
        if (fst == std::string::npos) return "";
        size_t lst = str.find_last_not_of(" \t\r\n");
        return str.substr(fst, lst - fst + 1);
    }
    static bool IsEmpty(const std::string& line) {
        std::string tmp = Trim(line);
        return tmp.empty() || tmp.front() == ';' || tmp.front() == '#';
    }
    static bool IsValidName(const std::string& name) {
        return std::all_of(name.begin(), name.end(),
            [](char c) {
                return std::isalnum((uint8_t)(c)) || c == '_' || c == '.' || c == '-';
            }
        );
    }
    static std::string NormalizeName(const std::string& name) {
        std::string ret = Trim(name);
        if (ret.empty())
            return "";
        for (char& c : ret)
            c = (char)::tolower(c);
        if (!IsValidName(ret))
            return "";
        return ret;
    }
    template<typename T>
    concept NoConst = !std::is_const_v<T>;
    struct BoundVal {
        void* ptr{ NULL };
        std::type_index tpid{ typeid(void) };
        std::function<void(const std::string&)> setval;
        std::function<std::string()> getval;

        template<NoConst T>
        BoundVal(T* var) :
            ptr((void*)(var)),
            tpid(typeid(T)),
            setval([var](const std::string& s) { T val; if (Convert(s, val)) *var = val; }),
            getval([var]() { return Convert(*var); }) {
        }
        template<NoConst T>
        BoundVal(T& var) : BoundVal(&var) {}
    };
    struct IniBinder {
        std::map<std::string, std::map<std::string, BoundVal>> bind;
    };
    template <NoConst T>
    static bool Bind(IniBinder& ib, const std::string& section, const std::string& key, T* var) {
        if (var == NULL)
            return false;
        std::string normsec = NormalizeName(section);
        std::string normkey = NormalizeName(key);
        if (normkey.empty())
            return false;
        auto& secmap = ib.bind[normsec];
        if (secmap.find(normkey) != secmap.end())
            return false;
        secmap.emplace(normkey, BoundVal(var));
        return true;
    }
    template <NoConst T>
    static bool Bind(IniBinder& ib, const std::string& section, const std::string& key, T& var) {
        return Bind(ib, section, key, &var);
    }
    static int In(IniBinder& ib, const std::string& path) {
        int readcnt = 0;
        std::ifstream file(path);
        if (!file.is_open())
            return 0;
        std::string cursec{};
        bool secvalid = true;
        std::map<std::string, std::set<std::string>> keys;
        std::string line, trim;
        while (std::getline(file, line)) {
            if (line.size() >= 3 && line[0] == '\xEF' && line[1] == '\xBB' && line[2] == '\xBF')
                line.erase(0, 3);

            trim = Trim(line);
            if (IsEmpty(trim)) continue;
            if (trim.front() == '[' && trim.back() == ']') {
                cursec = trim.substr(1, trim.size() - 2);
                cursec = NormalizeName(cursec);
                if (cursec.empty()) {
                    secvalid = false;
                    continue;
                }
                secvalid = true;
                if (keys.find(cursec) == keys.end())
                    keys[cursec] = std::set<std::string>();
                continue;
            }
            if (!secvalid)
                continue;
            size_t eqpos = trim.find('=');
            if (eqpos == std::string::npos)
                continue;
            std::string key = Trim(trim.substr(0, eqpos));
            std::string val = Trim(trim.substr(eqpos + 1));
            if (key.empty()) continue;
            key = NormalizeName(key);
            if (key.empty()) continue;
            auto& keyset = keys[cursec];
            if (!keyset.insert(key).second)
                continue;
            auto secit = ib.bind.find(cursec);
            if (secit != ib.bind.end()) {
                auto keyit = secit->second.find(key);
                if (keyit != secit->second.end()) {
                    keyit->second.setval(val);
                    readcnt++;
                }
            }
        }

        file.close();
        return readcnt;
    }
    static bool Out(IniBinder& ib, const std::string& path) {
        std::ofstream file(path);
        if (!file.is_open())
            return false;
        for (const auto& secpair : ib.bind) {
            const auto& sec = secpair.first;
            const auto& keyval = secpair.second;
            if (keyval.empty()) continue;
            if (!sec.empty())
                file << "[" << sec << "]\n";
            for (const auto& kv : keyval)
                file << kv.first << "=" << kv.second.getval() << "\n";
            if (!sec.empty())
                file << "\n";
        }

        file.close();
        return true;
    }
}
#define FILE_INI_H
#endif