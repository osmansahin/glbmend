// A small JSON tree that gives back what it does not understand unchanged: numbers and strings keep
// the spelling of the file, objects keep the order of their members.
#pragma once
#include <cstdint>
#include <cstdlib>
#include <charconv>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace mk {

struct Json {
    enum class Kind { Plain, String, Array, Object }; // Plain: number, true, false, null
    Kind kind = Kind::Plain;
    std::string text = "null"; // spelling of a plain value, or a string with its escapes and without quotes
    std::vector<Json> items;        // of an array, or the values of an object
    std::vector<std::string> names; // of the values of an object

    static Json plain(std::string s) { Json j; j.text = std::move(s); return j; }
    static Json integer(size_t v) { return plain(std::to_string(v)); }
    static Json number(double v) {
        char b[48];
        return plain(std::string(b, std::to_chars(b, b + sizeof b, v, std::chars_format::general, 9).ptr));
    }
    static Json array() { Json j; j.kind = Kind::Array; j.text.clear(); return j; }
    static Json object() { Json j; j.kind = Kind::Object; j.text.clear(); return j; }
    static Json string(std::string_view s) { // from plain UTF-8
        Json j;
        j.kind = Kind::String;
        j.text.clear();
        for (char c : s) {
            if (c == '"' || c == '\\') { j.text += '\\'; j.text += c; }
            else if (static_cast<unsigned char>(c) < 32) {
                static const char* hex = "0123456789abcdef";
                j.text += "\\u00";
                j.text += hex[c >> 4 & 15];
                j.text += hex[c & 15];
            } else j.text += c;
        }
        return j;
    }

    const Json* find(std::string_view key) const {
        for (size_t i = 0; i < names.size(); i++) if (names[i] == key) return &items[i];
        return nullptr;
    }
    Json* find(std::string_view key) { return const_cast<Json*>(static_cast<const Json*>(this)->find(key)); }
    Json& set(std::string_view key, Json value) {
        if (Json* j = find(key)) return *j = std::move(value);
        names.emplace_back(key);
        items.push_back(std::move(value));
        return items.back();
    }
    void erase(std::string_view key) {
        for (size_t i = 0; i < names.size(); i++)
            if (names[i] == key) {
                names.erase(names.begin() + std::ptrdiff_t(i));
                items.erase(items.begin() + std::ptrdiff_t(i));
                return;
            }
    }
    // Member arrays; an absent one counts as empty.
    const std::vector<Json>& list(std::string_view key) const {
        static const std::vector<Json> none;
        const Json* j = find(key);
        return j && j->kind == Kind::Array ? j->items : none;
    }
    double asNumber() const {
        double v = 0;
        auto r = std::from_chars(text.data(), text.data() + text.size(), v);
        if (kind != Kind::Plain || r.ec != std::errc() || r.ptr != text.data() + text.size()) throw std::runtime_error("a number was expected in the JSON part");
        return v;
    }
    size_t asIndex() const {
        const double v = asNumber();
        if (!(v >= 0 && v < 9e15) || v != double(size_t(v))) throw std::runtime_error("an index was expected in the JSON part");
        return size_t(v);
    }
    double numberOr(std::string_view key, double other) const { const Json* j = find(key); return j ? j->asNumber() : other; }
    size_t indexOr(std::string_view key, size_t other) const { const Json* j = find(key); return j ? j->asIndex() : other; }
    bool operator==(const Json& o) const { return kind == o.kind && text == o.text && items == o.items && names == o.names; }

    std::string utf8() const { // the string without escapes
        std::string o;
        auto hex = [&](size_t at) { return at + 4 <= text.size() ? uint32_t(std::strtoul(text.substr(at, 4).c_str(), nullptr, 16)) : 0xFFFDu; };
        for (size_t i = 0; i < text.size(); i++) {
            if (text[i] != '\\' || i + 1 >= text.size()) { o += text[i]; continue; }
            const char c = text[++i];
            if (c == 'n') o += '\n';
            else if (c == 't') o += '\t';
            else if (c == 'r') o += '\r';
            else if (c == 'b') o += '\b';
            else if (c == 'f') o += '\f';
            else if (c != 'u') o += c;
            else {
                uint32_t u = hex(i + 1);
                i += 4;
                if (u >= 0xD800 && u < 0xDC00 && i + 2 < text.size() && text[i + 1] == '\\' && text[i + 2] == 'u') {
                    u = 0x10000 + ((u - 0xD800) << 10) + (hex(i + 3) - 0xDC00);
                    i += 6;
                }
                if (u < 0x80) o += char(u);
                else if (u < 0x800) { o += char(0xC0 | u >> 6); o += char(0x80 | (u & 63)); }
                else if (u < 0x10000) { o += char(0xE0 | u >> 12); o += char(0x80 | (u >> 6 & 63)); o += char(0x80 | (u & 63)); }
                else { o += char(0xF0 | (u >> 18 & 7)); o += char(0x80 | (u >> 12 & 63)); o += char(0x80 | (u >> 6 & 63)); o += char(0x80 | (u & 63)); }
            }
        }
        return o;
    }

    void write(std::string& o) const {
        if (kind == Kind::Plain) o += text;
        else if (kind == Kind::String) { o += '"'; o += text; o += '"'; }
        else if (kind == Kind::Array) {
            o += '[';
            for (size_t i = 0; i < items.size(); i++) { if (i) o += ','; items[i].write(o); }
            o += ']';
        } else {
            o += '{';
            for (size_t i = 0; i < names.size(); i++) { if (i) o += ','; o += '"'; o += names[i]; o += "\":"; items[i].write(o); }
            o += '}';
        }
    }

    static Json parse(std::string_view s) {
        size_t at = 0;
        Json j = value(s, at, 0);
        space(s, at);
        if (at != s.size() && s[at] != '\0') wrong();
        return j;
    }

private:
    [[noreturn]] static void wrong() { throw std::runtime_error("the JSON part is damaged"); }
    static void space(std::string_view s, size_t& at) { while (at < s.size() && (s[at] == ' ' || s[at] == '\n' || s[at] == '\r' || s[at] == '\t')) at++; }
    static std::string quoted(std::string_view s, size_t& at) {
        const size_t from = ++at;
        while (at < s.size() && s[at] != '"') at += s[at] == '\\' ? 2 : 1;
        if (at >= s.size()) wrong();
        return std::string(s.substr(from, at++ - from));
    }
    static Json value(std::string_view s, size_t& at, int depth) {
        if (depth > 200) throw std::runtime_error("the JSON part is nested too deeply");
        space(s, at);
        if (at >= s.size()) wrong();
        Json j;
        if (s[at] == '"') {
            j.kind = Kind::String;
            j.text = quoted(s, at);
        } else if (s[at] == '[' || s[at] == '{') {
            const bool object = s[at] == '{';
            const char end = object ? '}' : ']';
            j = object ? Json::object() : Json::array();
            at++;
            space(s, at);
            if (at < s.size() && s[at] == end) { at++; return j; }
            for (;;) {
                std::string key;
                if (object) {
                    space(s, at);
                    if (at >= s.size() || s[at] != '"') wrong();
                    key = quoted(s, at);
                    space(s, at);
                    if (at >= s.size() || s[at++] != ':') wrong();
                }
                Json v = value(s, at, depth + 1);
                if (object) j.names.push_back(std::move(key));
                j.items.push_back(std::move(v));
                space(s, at);
                if (at >= s.size()) wrong();
                if (s[at] == ',') { at++; continue; }
                if (s[at++] != end) wrong();
                break;
            }
        } else {
            const size_t from = at;
            while (at < s.size() && (std::string_view("+-.").find(s[at]) != std::string_view::npos || (s[at] >= '0' && s[at] <= '9') || (s[at] >= 'a' && s[at] <= 'z') || s[at] == 'E')) at++;
            j.text = std::string(s.substr(from, at - from));
            if (j.text != "true" && j.text != "false" && j.text != "null") (void)j.asNumber();
        }
        return j;
    }
};

} // namespace mk
