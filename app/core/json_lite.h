// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: a small JSON reader (objects, arrays, strings, numbers, true/false/null) for web answers like PEGELONLINE's.
#pragma once
#include <cstdlib>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace sw::json {

struct Value {
    enum Kind { Null, Bool, Num, Str, Arr, Obj } kind = Null;
    double num = 0;
    std::string str;
    std::vector<Value> arr;
    std::vector<std::pair<std::string, Value>> obj;
    const Value* get(const std::string& k) const { for (const auto& kv : obj) if (kv.first == k) return &kv.second; return nullptr; }
    std::string s(const std::string& k) const { const Value* v = get(k); return v && v->kind == Str ? v->str : std::string(); }
    double n(const std::string& k, double d = 0) const { const Value* v = get(k); return v && v->kind == Num ? v->num : d; }
};

class Parser {
public:
    explicit Parser(const std::string& t) : t_(t) {}
    bool parse(Value& v) { ws(); if (!value(v, 0)) return false; ws(); return i_ == t_.size(); }
private:
    const std::string& t_;
    size_t i_ = 0;
    void ws() { while (i_ < t_.size() && (t_[i_] == ' ' || t_[i_] == '\n' || t_[i_] == '\r' || t_[i_] == '\t')) i_++; }
    bool lit(const char* w) { size_t n = 0; while (w[n]) n++; if (t_.compare(i_, n, w) != 0) return false; i_ += n; return true; }
    bool str(std::string& s) {
        if (i_ >= t_.size() || t_[i_] != '"') return false;
        i_++;
        while (i_ < t_.size() && t_[i_] != '"') {
            char c = t_[i_++];
            if (c != '\\') { s += c; continue; }
            if (i_ >= t_.size()) return false;
            c = t_[i_++];
            switch (c) {
            case 'n': s += '\n'; break; case 't': s += '\t'; break; case 'r': break; case 'b': case 'f': break;
            case 'u': {
                if (i_ + 4 > t_.size()) return false;
                unsigned cp = (unsigned)std::strtoul(t_.substr(i_, 4).c_str(), nullptr, 16);
                i_ += 4;
                if (cp < 0x80) s += (char)cp;
                else if (cp < 0x800) { s += (char)(0xC0 | (cp >> 6)); s += (char)(0x80 | (cp & 63)); }
                else { s += (char)(0xE0 | (cp >> 12)); s += (char)(0x80 | ((cp >> 6) & 63)); s += (char)(0x80 | (cp & 63)); }
                break;
            }
            default: s += c;
            }
        }
        if (i_ >= t_.size()) return false;
        i_++;
        return true;
    }
    bool value(Value& v, int depth) {
        if (depth > 64 || i_ >= t_.size()) return false;
        const char c = t_[i_];
        if (c == '{') {
            v.kind = Value::Obj; i_++; ws();
            if (i_ < t_.size() && t_[i_] == '}') { i_++; return true; }
            for (;;) {
                ws();
                std::pair<std::string, Value> kv;
                if (!str(kv.first)) return false;
                ws();
                if (i_ >= t_.size() || t_[i_] != ':') return false;
                i_++; ws();
                if (!value(kv.second, depth + 1)) return false;
                v.obj.push_back(std::move(kv));
                ws();
                if (i_ < t_.size() && t_[i_] == ',') { i_++; continue; }
                if (i_ < t_.size() && t_[i_] == '}') { i_++; return true; }
                return false;
            }
        }
        if (c == '[') {
            v.kind = Value::Arr; i_++; ws();
            if (i_ < t_.size() && t_[i_] == ']') { i_++; return true; }
            for (;;) {
                ws();
                Value x;
                if (!value(x, depth + 1)) return false;
                v.arr.push_back(std::move(x));
                ws();
                if (i_ < t_.size() && t_[i_] == ',') { i_++; continue; }
                if (i_ < t_.size() && t_[i_] == ']') { i_++; return true; }
                return false;
            }
        }
        if (c == '"') { v.kind = Value::Str; return str(v.str); }
        if (lit("true")) { v.kind = Value::Bool; v.num = 1; return true; }
        if (lit("false")) { v.kind = Value::Bool; return true; }
        if (lit("null")) { v.kind = Value::Null; return true; }
        char* e = nullptr;
        v.num = std::strtod(t_.c_str() + i_, &e);
        if (!e || e == t_.c_str() + i_) return false;
        i_ = (size_t)(e - t_.c_str());
        v.kind = Value::Num;
        return true;
    }
};
inline bool parse(const std::string& text, Value& out) { Parser p(text); return p.parse(out); }

}  // namespace sw::json
