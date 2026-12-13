#pragma once

#include <cctype>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

// ============================================================================
// Zero-Dependency Lightweight JSON Parser for ESP32 (Arduino IDE Ready)
// Eliminates external ArduinoJson library installation requirements.
// ============================================================================

namespace mini_json {

struct JsonValue {
    enum class Type { Null, Bool, Number, String, Array, Object };

    Type type = Type::Null;
    bool boolVal = false;
    double numVal = 0.0;
    std::string strVal;
    std::vector<JsonValue> arrVal;
    std::vector<std::pair<std::string, JsonValue>> objVal;

    bool isNull() const { return type == Type::Null; }
    bool isBool() const { return type == Type::Bool; }
    bool isNumber() const { return type == Type::Number; }
    bool isString() const { return type == Type::String; }
    bool isArray() const { return type == Type::Array; }
    bool isObject() const { return type == Type::Object; }

    const JsonValue* get(const char* key) const {
        if (type != Type::Object || key == nullptr) return nullptr;
        for (const auto& kv : objVal) {
            if (kv.first == key) return &kv.second;
        }
        return nullptr;
    }

    bool hasKey(const char* key) const {
        const JsonValue* v = get(key);
        return v != nullptr && !v->isNull();
    }

    int asInt(int def = 0) const {
        if (type == Type::Number) return static_cast<int>(numVal);
        if (type == Type::Bool) return boolVal ? 1 : 0;
        return def;
    }

    uint32_t asUInt(uint32_t def = 0) const {
        if (type == Type::Number && numVal >= 0.0) return static_cast<uint32_t>(numVal);
        return def;
    }

    float asFloat(float def = 0.0f) const {
        if (type == Type::Number) return static_cast<float>(numVal);
        if (type == Type::Bool) return boolVal ? 1.0f : 0.0f;
        return def;
    }

    bool asBool(bool def = false) const {
        if (type == Type::Bool) return boolVal;
        if (type == Type::Number) return numVal != 0.0;
        return def;
    }

    int getInt(const char* key, int def = 0) const {
        const JsonValue* v = get(key);
        return (v != nullptr && !v->isNull()) ? v->asInt(def) : def;
    }

    uint32_t getUInt(const char* key, uint32_t def = 0) const {
        const JsonValue* v = get(key);
        return (v != nullptr && !v->isNull()) ? v->asUInt(def) : def;
    }

    float getFloat(const char* key, float def = 0.0f) const {
        const JsonValue* v = get(key);
        return (v != nullptr && !v->isNull()) ? v->asFloat(def) : def;
    }

    bool getBool(const char* key, bool def = false) const {
        const JsonValue* v = get(key);
        return (v != nullptr && !v->isNull()) ? v->asBool(def) : def;
    }

    const char* getCStr(const char* key, const char* def = "") const {
        const JsonValue* v = get(key);
        return (v != nullptr && v->isString()) ? v->strVal.c_str() : def;
    }
};

class Parser {
public:
    Parser(const char* data, size_t len) : data_(data), len_(len), pos_(0) {}

    bool parse(JsonValue& out, const char** errOut) {
        skipWs();
        if (!parseValue(out, 0)) {
            if (errOut) *errOut = err_;
            return false;
        }
        skipWs();
        if (pos_ != len_) {
            err_ = "Trailing characters after JSON";
            if (errOut) *errOut = err_;
            return false;
        }
        return true;
    }

private:
    static constexpr int kMaxDepth = 16;

    const char* data_;
    size_t len_;
    size_t pos_;
    const char* err_ = "Invalid JSON";

    void skipWs() {
        while (pos_ < len_) {
            char c = data_[pos_];
            if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
                ++pos_;
            } else {
                break;
            }
        }
    }

    bool parseValue(JsonValue& out, int depth) {
        if (depth > kMaxDepth) {
            err_ = "JSON nesting too deep";
            return false;
        }
        skipWs();
        if (pos_ >= len_) {
            err_ = "Unexpected end of JSON";
            return false;
        }
        char c = data_[pos_];
        if (c == '{') return parseObject(out, depth + 1);
        if (c == '[') return parseArray(out, depth + 1);
        if (c == '"') {
            out.type = JsonValue::Type::String;
            return parseString(out.strVal);
        }
        if (c == 't' && pos_ + 4 <= len_ && memcmp(data_ + pos_, "true", 4) == 0) {
            pos_ += 4;
            out.type = JsonValue::Type::Bool;
            out.boolVal = true;
            return true;
        }
        if (c == 'f' && pos_ + 5 <= len_ && memcmp(data_ + pos_, "false", 5) == 0) {
            pos_ += 5;
            out.type = JsonValue::Type::Bool;
            out.boolVal = false;
            return true;
        }
        if (c == 'n' && pos_ + 4 <= len_ && memcmp(data_ + pos_, "null", 4) == 0) {
            pos_ += 4;
            out.type = JsonValue::Type::Null;
            return true;
        }
        if (c == '-' || (c >= '0' && c <= '9')) {
            return parseNumber(out);
        }
        err_ = "Unexpected token";
        return false;
    }

    bool parseString(std::string& out) {
        if (pos_ >= len_ || data_[pos_] != '"') {
            err_ = "Expected '\"'";
            return false;
        }
        ++pos_;
        out.clear();
        while (pos_ < len_) {
            char c = data_[pos_++];
            if (c == '"') return true;
            if (c == '\\') {
                if (pos_ >= len_) {
                    err_ = "Unterminated escape";
                    return false;
                }
                char esc = data_[pos_++];
                switch (esc) {
                    case '"':  out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/':  out.push_back('/'); break;
                    case 'b':  out.push_back('\b'); break;
                    case 'f':  out.push_back('\f'); break;
                    case 'n':  out.push_back('\n'); break;
                    case 'r':  out.push_back('\r'); break;
                    case 't':  out.push_back('\t'); break;
                    default:   out.push_back(esc); break;
                }
            } else {
                out.push_back(c);
            }
        }
        err_ = "Unterminated string";
        return false;
    }

    bool parseNumber(JsonValue& out) {
        size_t start = pos_;
        if (data_[pos_] == '-') ++pos_;
        bool hasDigits = false;
        while (pos_ < len_ && data_[pos_] >= '0' && data_[pos_] <= '9') {
            hasDigits = true;
            ++pos_;
        }
        if (!hasDigits) {
            err_ = "Invalid number";
            return false;
        }
        if (pos_ < len_ && data_[pos_] == '.') {
            ++pos_;
            while (pos_ < len_ && data_[pos_] >= '0' && data_[pos_] <= '9') ++pos_;
        }
        if (pos_ < len_ && (data_[pos_] == 'e' || data_[pos_] == 'E')) {
            ++pos_;
            if (pos_ < len_ && (data_[pos_] == '+' || data_[pos_] == '-')) ++pos_;
            while (pos_ < len_ && data_[pos_] >= '0' && data_[pos_] <= '9') ++pos_;
        }
        char buf[48];
        size_t n = pos_ - start;
        if (n >= sizeof(buf)) {
            err_ = "Number too long";
            return false;
        }
        memcpy(buf, data_ + start, n);
        buf[n] = '\0';
        out.type = JsonValue::Type::Number;
        out.numVal = std::strtod(buf, nullptr);
        return true;
    }

    bool parseArray(JsonValue& out, int depth) {
        ++pos_;  // skip '['
        out.type = JsonValue::Type::Array;
        out.arrVal.clear();
        skipWs();
        if (pos_ < len_ && data_[pos_] == ']') {
            ++pos_;
            return true;
        }
        while (pos_ < len_) {
            JsonValue elem;
            if (!parseValue(elem, depth)) return false;
            out.arrVal.push_back(std::move(elem));
            skipWs();
            if (pos_ >= len_) {
                err_ = "Unterminated array";
                return false;
            }
            if (data_[pos_] == ']') {
                ++pos_;
                return true;
            }
            if (data_[pos_] != ',') {
                err_ = "Expected ',' or ']' in array";
                return false;
            }
            ++pos_;
        }
        err_ = "Unterminated array";
        return false;
    }

    bool parseObject(JsonValue& out, int depth) {
        ++pos_;  // skip '{'
        out.type = JsonValue::Type::Object;
        out.objVal.clear();
        skipWs();
        if (pos_ < len_ && data_[pos_] == '}') {
            ++pos_;
            return true;
        }
        while (pos_ < len_) {
            skipWs();
            std::string key;
            if (!parseString(key)) return false;
            skipWs();
            if (pos_ >= len_ || data_[pos_] != ':') {
                err_ = "Expected ':' after key";
                return false;
            }
            ++pos_;
            JsonValue val;
            if (!parseValue(val, depth)) return false;
            out.objVal.emplace_back(std::move(key), std::move(val));
            skipWs();
            if (pos_ >= len_) {
                err_ = "Unterminated object";
                return false;
            }
            if (data_[pos_] == '}') {
                ++pos_;
                return true;
            }
            if (data_[pos_] != ',') {
                err_ = "Expected ',' or '}' in object";
                return false;
            }
            ++pos_;
        }
        err_ = "Unterminated object";
        return false;
    }
};

inline bool parseJson(const char* data, size_t len, JsonValue& out, const char** errOut = nullptr) {
    Parser parser(data, len);
    return parser.parse(out, errOut);
}

}  // namespace mini_json
