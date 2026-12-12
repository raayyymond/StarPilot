// json.hpp - a tiny JSON reader / writer, just enough for the golden vectors (objects, arrays, strings, numbers,
// true/false/null as numbers/null). Integers keep full 64-bit precision. Test code only; allocates freely.
#ifndef PL_JSON_HPP
#define PL_JSON_HPP

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <utility>
#include <vector>

namespace pljson {

struct Value {
    enum Type { Null, Num, Str, Arr, Obj } type = Null;
    bool integral = false, neg = false;
    uint64_t u = 0;     // magnitude of an integral number
    double d = 0;       // value of a non-integral number
    std::string s;
    std::vector<Value> a;
    std::vector<std::pair<std::string, Value>> o;

    static Value number(double v) { Value x; x.type = Num; x.d = v; return x; }
    static Value uinteger(uint64_t v) { Value x; x.type = Num; x.integral = true; x.u = v; return x; }
    static Value integer(int64_t v) { Value x; x.type = Num; x.integral = true; x.neg = v < 0; x.u = v < 0 ? 0 - static_cast<uint64_t>(v) : static_cast<uint64_t>(v); return x; }
    static Value string(const std::string& v) { Value x; x.type = Str; x.s = v; return x; }
    static Value array() { Value x; x.type = Arr; return x; }
    static Value object() { Value x; x.type = Obj; return x; }

    const Value* get(const std::string& k) const {
        for (const auto& kv : o) if (kv.first == k) return &kv.second;
        return nullptr;
    }
    void set(const std::string& k, Value v) { o.emplace_back(k, std::move(v)); }
    double as_double() const { return integral ? (neg ? -static_cast<double>(u) : static_cast<double>(u)) : d; }
    uint64_t as_u64() const { return integral ? (neg ? 0 - u : u) : static_cast<uint64_t>(static_cast<int64_t>(d)); }
};

// Deep equality: numbers equal if both integral and identical, else if their double values are equal; object key
// order is ignored.
inline bool equal(const Value& x, const Value& y) {
    if (x.type != y.type) return false;
    switch (x.type) {
        case Value::Null: return true;
        case Value::Num:
            if (x.integral && y.integral) return x.u == y.u && (x.neg == y.neg || x.u == 0);
            return x.as_double() == y.as_double();
        case Value::Str: return x.s == y.s;
        case Value::Arr:
            if (x.a.size() != y.a.size()) return false;
            for (size_t i = 0; i < x.a.size(); i++) if (!equal(x.a[i], y.a[i])) return false;
            return true;
        case Value::Obj:
            if (x.o.size() != y.o.size()) return false;
            for (const auto& kv : x.o) { const Value* v = y.get(kv.first); if (!v || !equal(kv.second, *v)) return false; }
            return true;
    }
    return false;
}

namespace detail {
struct Parser {
    const char* p;
    const char* end;
    std::string err;
    void ws() { while (p < end && (*p == ' ' || *p == '\n' || *p == '\t' || *p == '\r')) p++; }
    bool fail(const char* m) { if (err.empty()) err = m; return false; }
    bool str(std::string* out) {
        if (p >= end || *p != '"') return fail("string expected");
        p++;
        out->clear();
        while (p < end && *p != '"') {
            if (*p == '\\') {
                p++;
                if (p >= end) return fail("bad escape");
                switch (*p) {
                    case 'n': out->push_back('\n'); break; case 't': out->push_back('\t'); break;
                    case 'r': out->push_back('\r'); break; case '"': out->push_back('"'); break;
                    case '\\': out->push_back('\\'); break; case '/': out->push_back('/'); break;
                    case 'u': {
                        if (end - p < 5) return fail("bad \\u");
                        out->push_back(static_cast<char>(strtol(std::string(p + 1, 4).c_str(), nullptr, 16)));
                        p += 4;
                        break;
                    }
                    default: return fail("bad escape");
                }
                p++;
            } else {
                out->push_back(*p++);
            }
        }
        if (p >= end) return fail("unterminated string");
        p++;
        return true;
    }
    bool value(Value* v) {
        ws();
        if (p >= end) return fail("unexpected end");
        if (*p == '{') {
            p++;
            *v = Value::object();
            ws();
            if (p < end && *p == '}') { p++; return true; }
            for (;;) {
                ws();
                std::string k;
                if (!str(&k)) return false;
                ws();
                if (p >= end || *p != ':') return fail("':' expected");
                p++;
                Value c;
                if (!value(&c)) return false;
                v->o.emplace_back(k, std::move(c));
                ws();
                if (p < end && *p == ',') { p++; continue; }
                if (p < end && *p == '}') { p++; return true; }
                return fail("',' or '}' expected");
            }
        }
        if (*p == '[') {
            p++;
            *v = Value::array();
            ws();
            if (p < end && *p == ']') { p++; return true; }
            for (;;) {
                Value c;
                if (!value(&c)) return false;
                v->a.push_back(std::move(c));
                ws();
                if (p < end && *p == ',') { p++; continue; }
                if (p < end && *p == ']') { p++; return true; }
                return fail("',' or ']' expected");
            }
        }
        if (*p == '"') { v->type = Value::Str; return str(&v->s); }
        if (end - p >= 4 && !strncmp(p, "null", 4)) { p += 4; *v = Value(); return true; }
        if (end - p >= 4 && !strncmp(p, "true", 4)) { p += 4; *v = Value::uinteger(1); return true; }
        if (end - p >= 5 && !strncmp(p, "false", 5)) { p += 5; *v = Value::uinteger(0); return true; }
        // number
        const char* s = p;
        bool neg = false, isint = true;
        if (p < end && *p == '-') { neg = true; p++; }
        while (p < end && ((*p >= '0' && *p <= '9') || *p == '.' || *p == 'e' || *p == 'E' || *p == '+' || *p == '-')) {
            if (*p == '.' || *p == 'e' || *p == 'E') isint = false;
            p++;
        }
        if (p == s) return fail("value expected");
        const std::string tok(s, p);
        if (isint) {
            *v = Value::uinteger(strtoull(tok.c_str() + (neg ? 1 : 0), nullptr, 10));
            v->neg = neg;
        } else {
            *v = Value::number(strtod(tok.c_str(), nullptr));
        }
        return true;
    }
};
}  // namespace detail

// Parse text into *out. Returns false and fills *err on a syntax error.
inline bool parse(const std::string& text, Value* out, std::string* err) {
    detail::Parser ps{text.data(), text.data() + text.size(), ""};
    if (!ps.value(out)) { if (err) *err = ps.err; return false; }
    ps.ws();
    if (ps.p != ps.end) { if (err) *err = "trailing characters"; return false; }
    return true;
}

namespace detail {
inline void write_str(const std::string& s, std::string* o) {
    o->push_back('"');
    for (char c : s) {
        if (c == '"' || c == '\\') { o->push_back('\\'); o->push_back(c); }
        else if (c == '\n') o->append("\\n");
        else if (static_cast<unsigned char>(c) < 0x20) { char b[8]; snprintf(b, sizeof b, "\\u%04x", c); o->append(b); }
        else o->push_back(c);
    }
    o->push_back('"');
}
inline bool simple(const Value& v) {  // scalars and arrays of scalars print on one line
    if (v.type == Value::Obj) return false;
    if (v.type == Value::Arr) for (const auto& c : v.a) if (c.type == Value::Obj || c.type == Value::Arr) return false;
    return true;
}
inline void write(const Value& v, int ind, std::string* o) {
    char b[64];
    switch (v.type) {
        case Value::Null: o->append("null"); break;
        case Value::Num:
            if (v.integral) { snprintf(b, sizeof b, "%s%llu", v.neg && v.u ? "-" : "", static_cast<unsigned long long>(v.u)); o->append(b); }
            else {
                snprintf(b, sizeof b, "%.9g", v.d);
                o->append(b);
                if (!strpbrk(b, ".eEn")) o->append(".0");  // keep floats looking like floats
            }
            break;
        case Value::Str: write_str(v.s, o); break;
        case Value::Arr:
            if (v.a.empty()) { o->append("[]"); break; }
            if (simple(v)) {
                o->push_back('[');
                for (size_t i = 0; i < v.a.size(); i++) { if (i) o->append(", "); write(v.a[i], ind, o); }
                o->push_back(']');
            } else {
                o->append("[\n");
                for (size_t i = 0; i < v.a.size(); i++) {
                    o->append(static_cast<size_t>(ind + 2), ' ');
                    write(v.a[i], ind + 2, o);
                    o->append(i + 1 < v.a.size() ? ",\n" : "\n");
                }
                o->append(static_cast<size_t>(ind), ' ');
                o->push_back(']');
            }
            break;
        case Value::Obj:
            if (v.o.empty()) { o->append("{}"); break; }
            o->append("{\n");
            for (size_t i = 0; i < v.o.size(); i++) {
                o->append(static_cast<size_t>(ind + 2), ' ');
                write_str(v.o[i].first, o);
                o->append(": ");
                write(v.o[i].second, ind + 2, o);
                o->append(i + 1 < v.o.size() ? ",\n" : "\n");
            }
            o->append(static_cast<size_t>(ind), ' ');
            o->push_back('}');
            break;
    }
}
}  // namespace detail

// Canonical text of a value (2-space indent, keys in insertion order, trailing newline).
inline std::string to_string(const Value& v) {
    std::string o;
    detail::write(v, 0, &o);
    o.push_back('\n');
    return o;
}

}  // namespace pljson
#endif
