#pragma once
#include "BasicHeaders.h"

namespace File_Operator {
    namespace JsonFile {

        struct JsonValue {
            enum class Type : uint8_t { Null = 0, Bool = 1, Number = 2, String = 3, Array = 4, Object = 5 };
            Type type;
            bool bval;
            double num;
            std::string str;
            std::vector<JsonValue> arr;
            std::vector<std::pair<std::string, JsonValue>> obj;
            JsonValue() : type(Type::Null), bval(false), num(0.0) {}
        };

        static const JsonValue* Find(const JsonValue& v, const std::string& key) {
            if (v.type != JsonValue::Type::Object) return nullptr;
            for (const auto& kv : v.obj)
                if (kv.first == key) return &kv.second;
            return nullptr;
        }
        static bool GetNumber(const JsonValue& v, const std::string& key, double& out) {
            const JsonValue* p = Find(v, key);
            if (!p || p->type != JsonValue::Type::Number) return false;
            out = p->num;
            return true;
        }
        static bool GetInt(const JsonValue& v, const std::string& key, int& out) {
            double d;
            if (!GetNumber(v, key, d)) return false;
            out = (int)d;
            return true;
        }
        static bool GetString(const JsonValue& v, const std::string& key, std::string& out) {
            const JsonValue* p = Find(v, key);
            if (!p || p->type != JsonValue::Type::String) return false;
            out = p->str;
            return true;
        }
        static const JsonValue* GetObject(const JsonValue& v, const std::string& key) {
            const JsonValue* p = Find(v, key);
            return (p && p->type == JsonValue::Type::Object) ? p : nullptr;
        }
        static const JsonValue* GetArray(const JsonValue& v, const std::string& key) {
            const JsonValue* p = Find(v, key);
            return (p && p->type == JsonValue::Type::Array) ? p : nullptr;
        }

        static void AppendUtf8(std::string& out, uint32_t cp) {
            if (cp <= 0x7F) out += (char)cp;
            else if (cp <= 0x7FF) {
                out += (char)(0xC0 | (cp >> 6));
                out += (char)(0x80 | (cp & 0x3F));
            }
            else if (cp <= 0xFFFF) {
                out += (char)(0xE0 | (cp >> 12));
                out += (char)(0x80 | ((cp >> 6) & 0x3F));
                out += (char)(0x80 | (cp & 0x3F));
            }
            else {
                out += (char)(0xF0 | (cp >> 18));
                out += (char)(0x80 | ((cp >> 12) & 0x3F));
                out += (char)(0x80 | ((cp >> 6) & 0x3F));
                out += (char)(0x80 | (cp & 0x3F));
            }
        }

        static bool Parse(const std::string& text, JsonValue& root, std::string& err) {
            size_t i = 0;
            auto skipWs = [&]() {
                while (i < text.size() && (text[i] == ' ' || text[i] == '\t' || text[i] == '\n' || text[i] == '\r')) ++i;
                };
            auto parseString = [&](std::string& out) -> bool {
                if (i >= text.size() || text[i] != '"') { err = "expected string"; return false; }
                ++i;
                out.clear();
                while (i < text.size()) {
                    const char c = text[i];
                    if (c == '"') { ++i; return true; }
                    if (c == '\\') {
                        ++i;
                        if (i >= text.size()) { err = "bad escape"; return false; }
                        const char e = text[i++];
                        switch (e) {
                        case '"': out += '"'; break;
                        case '\\': out += '\\'; break;
                        case '/': out += '/'; break;
                        case 'b': out += '\b'; break;
                        case 'f': out += '\f'; break;
                        case 'n': out += '\n'; break;
                        case 'r': out += '\r'; break;
                        case 't': out += '\t'; break;
                        case 'u': {
                            if (i + 4 > text.size()) { err = "bad unicode escape"; return false; }
                            uint32_t cp = 0;
                            for (int k = 0; k < 4; ++k) {
                                char h = text[i + k];
                                cp <<= 4;
                                if (h >= '0' && h <= '9') cp |= (uint32_t)(h - '0');
                                else if (h >= 'a' && h <= 'f') cp |= (uint32_t)(h - 'a' + 10);
                                else if (h >= 'A' && h <= 'F') cp |= (uint32_t)(h - 'A' + 10);
                                else { err = "bad hex digit"; return false; }
                            }
                            i += 4;
                            if (cp >= 0xD800 && cp <= 0xDBFF && i + 6 <= text.size() && text[i] == '\\' && text[i + 1] == 'u') {
                                uint32_t lo = 0;
                                for (int k = 0; k < 4; ++k) {
                                    char h = text[i + 2 + k];
                                    lo <<= 4;
                                    if (h >= '0' && h <= '9') lo |= (uint32_t)(h - '0');
                                    else if (h >= 'a' && h <= 'f') lo |= (uint32_t)(h - 'a' + 10);
                                    else if (h >= 'A' && h <= 'F') lo |= (uint32_t)(h - 'A' + 10);
                                    else { err = "bad hex digit"; return false; }
                                }
                                if (lo >= 0xDC00 && lo <= 0xDFFF) {
                                    cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
                                    i += 6;
                                }
                            }
                            AppendUtf8(out, cp);
                            break;
                        }
                        default: err = "bad escape char"; return false;
                        }
                    }
                    else {
                        out += c;
                        ++i;
                    }
                }
                err = "unterminated string";
                return false;
                };
            std::function<bool(JsonValue&)> parseValue;
            parseValue = [&](JsonValue& v) -> bool {
                skipWs();
                if (i >= text.size()) { err = "unexpected end of JSON"; return false; }
                const char c = text[i];
                if (c == '{') {
                    ++i;
                    v.type = JsonValue::Type::Object;
                    skipWs();
                    if (i < text.size() && text[i] == '}') { ++i; return true; }
                    while (true) {
                        skipWs();
                        std::string key;
                        if (!parseString(key)) return false;
                        skipWs();
                        if (i >= text.size() || text[i] != ':') { err = "expected ':'"; return false; }
                        ++i;
                        JsonValue val;
                        if (!parseValue(val)) return false;
                        v.obj.emplace_back(std::move(key), std::move(val));
                        skipWs();
                        if (i < text.size() && text[i] == ',') { ++i; continue; }
                        if (i < text.size() && text[i] == '}') { ++i; return true; }
                        err = "expected ',' or '}'";
                        return false;
                    }
                }
                if (c == '[') {
                    ++i;
                    v.type = JsonValue::Type::Array;
                    skipWs();
                    if (i < text.size() && text[i] == ']') { ++i; return true; }
                    while (true) {
                        JsonValue val;
                        if (!parseValue(val)) return false;
                        v.arr.push_back(std::move(val));
                        skipWs();
                        if (i < text.size() && text[i] == ',') { ++i; continue; }
                        if (i < text.size() && text[i] == ']') { ++i; return true; }
                        err = "expected ',' or ']'";
                        return false;
                    }
                }
                if (c == '"') {
                    v.type = JsonValue::Type::String;
                    return parseString(v.str);
                }
                if (text.compare(i, 4, "true") == 0) { v.type = JsonValue::Type::Bool; v.bval = true; i += 4; return true; }
                if (text.compare(i, 5, "false") == 0) { v.type = JsonValue::Type::Bool; v.bval = false; i += 5; return true; }
                if (text.compare(i, 4, "null") == 0) { v.type = JsonValue::Type::Null; i += 4; return true; }
                {
                    const size_t start = i;
                    if (i < text.size() && (text[i] == '-' || text[i] == '+')) ++i;
                    while (i < text.size() && std::isdigit((unsigned char)text[i])) ++i;
                    if (i < text.size() && text[i] == '.') { ++i; while (i < text.size() && std::isdigit((unsigned char)text[i])) ++i; }
                    if (i < text.size() && (text[i] == 'e' || text[i] == 'E')) {
                        ++i;
                        if (i < text.size() && (text[i] == '+' || text[i] == '-')) ++i;
                        while (i < text.size() && std::isdigit((unsigned char)text[i])) ++i;
                    }
                    if (i == start) { err = "invalid number"; return false; }
                    char* endp = nullptr;
                    v.num = std::strtod(text.c_str() + start, &endp);
                    if (endp != text.c_str() + i) { err = "invalid number"; return false; }
                    v.type = JsonValue::Type::Number;
                    return true;
                }
                };
            if (!parseValue(root)) return false;
            skipWs();
            if (i != text.size()) { err = "trailing characters after JSON"; return false; }
            return true;
        }

        static void Escape(const std::string& s, std::string& out) {
            out += '"';
            for (char c : s) {
                switch (c) {
                case '"': out += "\\\""; break;
                case '\\': out += "\\\\"; break;
                case '\b': out += "\\b"; break;
                case '\f': out += "\\f"; break;
                case '\n': out += "\\n"; break;
                case '\r': out += "\\r"; break;
                case '\t': out += "\\t"; break;
                default:
                    if ((unsigned char)c < 0x20) {
                        char buf[8];
                        std::snprintf(buf, sizeof(buf), "\\u%04X", (unsigned)c);
                        out += buf;
                    }
                    else out += c;
                }
            }
            out += '"';
        }

        static void Serialize(const JsonValue& v, std::string& out) {
            switch (v.type) {
            case JsonValue::Type::Null: out += "null"; break;
            case JsonValue::Type::Bool: out += (v.bval ? "true" : "false"); break;
            case JsonValue::Type::Number: {
                char buf[32];
                std::snprintf(buf, sizeof(buf), "%.17g", v.num);
                out += buf;
                break;
            }
            case JsonValue::Type::String: Escape(v.str, out); break;
            case JsonValue::Type::Array: {
                out += '[';
                for (size_t i = 0; i < v.arr.size(); ++i) {
                    if (i) out += ',';
                    Serialize(v.arr[i], out);
                }
                out += ']';
                break;
            }
            case JsonValue::Type::Object: {
                out += '{';
                for (size_t i = 0; i < v.obj.size(); ++i) {
                    if (i) out += ',';
                    Escape(v.obj[i].first, out);
                    out += ':';
                    Serialize(v.obj[i].second, out);
                }
                out += '}';
                break;
            }
            }
        }
    }
}