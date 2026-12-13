#pragma once
// SIDEPOD upload isolation, C++ half (docs POD_UPLOAD_ISOLATION.md 2.1, 4): header only, standard library only, tables from pod_isolation_gen.h
// (generated from common/pod_isolation.py). `scrub` is the bootlog text scrub; `is_pod_param` the initData key cut.
#include <algorithm>
#include <cctype>
#include <fstream>
#include <string>
#include <vector>

#include "common/pod_isolation_gen.h"

namespace pod_isolation {

inline bool is_pod_param(const std::string &key) {
  return key.rfind(pod_isolation_gen::kParamPrefix, 0) == 0;
}

namespace detail {

inline std::string lower(std::string s) {
  for (auto &c : s) c = (char)std::tolower((unsigned char)c);
  return s;
}

inline bool word_char(char c) { return std::isalnum((unsigned char)c) || c == '_'; }

inline bool has_word(const std::string &low, const std::string &w) {
  for (size_t p = low.find(w); p != std::string::npos; p = low.find(w, p + 1)) {
    const bool left = p == 0 || !word_char(low[p - 1]);
    const bool right = p + w.size() >= low.size() || !word_char(low[p + w.size()]);
    if (left && right) return true;
  }
  return false;
}

inline std::string hex4(unsigned v) {
  static const char *d = "0123456789abcdef";
  return std::string{d[(v >> 12) & 15], d[(v >> 8) & 15], d[(v >> 4) & 15], d[v & 15]};
}

// idVendor=2207, idProduct=0020 (kernel form) or 2207:0020 (lsusb form), `low` lower-cased
// Review rpl4 item 1: the pod's SoC serial (pod_isolation.py is_pod_serial states the rule and its source): 10 to 23 ASCII letters / digits, both kinds
// present, at least 5 different characters. `low` is lower-cased. A recorded value of any other shape is never trusted (it is matched inside stock lines).
inline bool is_pod_serial(const std::string &low) {
  if (low.size() < pod_isolation_gen::kSerialMin || low.size() > pod_isolation_gen::kSerialMax) return false;
  bool digit = false, alpha = false;
  bool seen[256] = {};
  unsigned distinct = 0;
  for (char ch : low) {
    const unsigned char c = (unsigned char)ch;
    if (c >= '0' && c <= '9') digit = true;
    else if (c >= 'a' && c <= 'z') alpha = true;
    else return false;
    if (!seen[c]) { seen[c] = true; distinct++; }
  }
  return digit && alpha && distinct >= pod_isolation_gen::kSerialDistinct;
}

// `low` contains `w` as a whole token: the characters around it are not letters or digits (or the line ends there).
inline bool has_token(const std::string &low, const std::string &w) {
  for (size_t p = low.find(w); !w.empty() && p != std::string::npos; p = low.find(w, p + 1)) {
    const bool left = p == 0 || !std::isalnum((unsigned char)low[p - 1]);
    const bool right = p + w.size() >= low.size() || !std::isalnum((unsigned char)low[p + w.size()]);
    if (left && right) return true;
  }
  return false;
}

inline bool has_pod_id_pair(const std::string &low) {
  for (const auto &id : pod_isolation_gen::kUsbIds) {
    const std::string v = hex4(id.vendor), p = hex4(id.product);
    if (low.find("idvendor=" + v + ", idproduct=" + p) != std::string::npos || low.find(v + ":" + p) != std::string::npos) return true;
  }
  return false;
}

// Token rule: the line carries a pod identifier. The bare word "sidepod" is not one (it is also a branch name); "SidePod" is the Params prefix
// and is compared case-sensitively.
inline bool token_line(const std::string &line, const std::string &low, const std::vector<std::string> &serials = {}) {
  if (line.find(pod_isolation_gen::kParamPrefix) != std::string::npos) return true;
  for (const auto &s : serials) if (is_pod_serial(s) && has_token(low, s)) return true;   // a serial the pod side has seen (lower case): re-validated, whole token only
  if (has_pod_id_pair(low)) return true;
  for (const char *s : pod_isolation_gen::kUsbStrings) if (low.find(lower(s)) != std::string::npos) return true;
  for (const char *s : pod_isolation_gen::kPathTokens) if (low.find(lower(s)) != std::string::npos) return true;
  for (const char *s : pod_isolation_gen::kExeNames) if (has_word(low, lower(s))) return true;
  return false;
}

// The USB port named right after "usb " ("usb 1-1.2: ..."), "" when the line has none.
inline std::string port_of(const std::string &low) {
  for (size_t p = low.find("usb "); p != std::string::npos; p = low.find("usb ", p + 1)) {
    size_t i = p + 4, start = i;
    while (i < low.size() && std::isdigit((unsigned char)low[i])) i++;
    if (i == start || i >= low.size() || low[i] != '-') continue;
    i++;
    size_t second = i;
    while (i < low.size() && (std::isdigit((unsigned char)low[i]) || low[i] == '.')) i++;
    if (i == second || i >= low.size() || low[i] != ':') continue;
    return low.substr(start, i - start);
  }
  return "";
}

// The line names the port: " 1-1.2:" (so "usb 1-1.2:" and "hub 1-1.2:1.0:" match, "1-1.2.1:" and "1-1.20:" do not).
inline bool names_port(const std::string &low, const std::string &port) {
  const std::string key = port + ":";
  for (size_t p = low.find(key); p != std::string::npos; p = low.find(key, p + 1))
    if (p == 0 || low[p - 1] == ' ') return true;
  return false;
}

inline bool starts_identity(const std::string &low, const std::string &port) {  // "usb P: Product:" / "Manufacturer:" / "SerialNumber:"
  size_t p = low.find("usb " + port + ":");
  if (p == std::string::npos) return false;
  p += 4 + port.size() + 1;
  while (p < low.size() && low[p] == ' ') p++;
  const std::string rest = low.substr(p);
  return rest.rfind("product:", 0) == 0 || rest.rfind("manufacturer:", 0) == 0 || rest.rfind("serialnumber:", 0) == 0;
}

// "usb P: new high-speed USB device number N", "usb P: New USB device found, ...": the start of an enumeration (not "reset ... device number")
inline bool is_enumeration(const std::string &low) {
  if (low.find("new usb device found") != std::string::npos) return true;
  const size_t p = low.find("usb device number");
  return p != std::string::npos && low.rfind(": new ", p) != std::string::npos;
}

}  // namespace detail

// The serials the pod side has seen: `<pod root>/known_serials`, one per line (podlogd appends the serial of every podLinkState pod). Lower-cased;
// every line is re-validated with the writer's rule (detail::is_pod_serial) and a bad line is ignored, never trusted; a missing or unreadable file is an
// empty list.
inline std::vector<std::string> read_known_serials(const std::string &pod_root) {
  std::vector<std::string> out;
  try {
    std::ifstream f(pod_root + "/known_serials");
    for (std::string line; std::getline(f, line);) {
      while (!line.empty() && std::isspace((unsigned char)line.back())) line.pop_back();
      size_t b = 0;
      while (b < line.size() && std::isspace((unsigned char)line[b])) b++;
      line = detail::lower(line.substr(b));
      if (detail::is_pod_serial(line)) out.push_back(line);
    }
  } catch (...) {
    out.clear();
  }
  return out;
}

// Bootlog scrub (docs 4): token rule, port session rule, orphan identity rule. Lines keep their endings; text without pod content is returned
// byte-identical. On an internal error the text is replaced by the fixed `[scrub error]` (privacy first, one field of one bootlog).
// `known_serials` (lower case, from read_known_serials): a line that contains one is a pod line.
inline std::string scrub(const std::string &text, const std::vector<std::string> &known_serials = {}) {
  try {
    std::vector<std::string> lines, low;
    for (size_t pos = 0; pos < text.size();) {
      size_t end = text.find('\n', pos);
      end = (end == std::string::npos) ? text.size() : end + 1;
      lines.push_back(text.substr(pos, end - pos));
      low.push_back(detail::lower(lines.back()));
      pos = end;
    }
    const size_t n = lines.size();
    std::vector<bool> tok(n, false);
    for (size_t i = 0; i < n; i++) tok[i] = detail::token_line(lines[i], low[i], known_serials);
    std::vector<bool> drop = tok;

    // port sessions: from the "new ... USB device number" line before a "New USB device found" up to the next disconnect of that port, or to
    // the line before the port's next enumeration (a "new ... USB device number" or "New USB device found" line: whatever follows is another device,
    // stock unless it shows pod evidence itself). The session is a pod's when ANY line of the port inside it shows pod evidence (the id pair on the
    // found line, or a pod string on the Product / Manufacturer line, or a known serial): a pod recognised by its strings only is a session too.
    for (size_t i = 0; i < n; i++) {
      if (low[i].find("new usb device found") == std::string::npos) continue;
      const std::string port = detail::port_of(low[i]);
      if (port.empty()) continue;
      size_t start = i;
      for (size_t j = i; j-- > 0;) {
        if (detail::names_port(low[j], port) && (low[j].find("usb disconnect") != std::string::npos || low[j].find("new usb device found") != std::string::npos)) break;
        if (detail::names_port(low[j], port) && low[j].find("usb device number") != std::string::npos) { start = j; break; }
      }
      size_t last = n - 1;
      for (size_t k = i + 1; k < n; k++) {
        if (!detail::names_port(low[k], port)) continue;
        if (low[k].find("usb disconnect") != std::string::npos) { last = k; break; }
        if (detail::is_enumeration(low[k])) { last = k - 1; break; }
      }
      bool pod = false;
      for (size_t k = start; k <= last && !pod; k++) pod = tok[k] && detail::names_port(low[k], port);
      if (!pod) continue;
      for (size_t k = start; k <= last; k++)
        if (detail::names_port(low[k], port)) drop[k] = true;
    }

    // orphan identity lines: a Product / Manufacturer / SerialNumber line whose port has no "New USB device found" earlier in this text (a ring that
    // starts inside an attach). Dropped only on positive pod evidence: some line of the same uninterrupted run of identity lines of that port is a pod
    // line (a pod string or id pair). The panda's identity lines at the start of a ring are stock and stay.
    std::vector<std::string> found;
    for (size_t i = 0; i < n; i++) {
      const std::string port = detail::port_of(low[i]);
      if (port.empty()) continue;
      if (low[i].find("new usb device found") != std::string::npos) { found.push_back(port); continue; }
      if (!detail::starts_identity(low[i], port) || std::find(found.begin(), found.end(), port) != found.end()) continue;
      bool evidence = tok[i];
      for (size_t j = i; j-- > 0 && !evidence;) {      // pod evidence earlier on the same port, back to its last disconnect or enumeration
        if (!detail::names_port(low[j], port)) continue;
        if (low[j].find("usb disconnect") != std::string::npos || detail::is_enumeration(low[j])) break;
        evidence = tok[j];
      }
      for (size_t j = i + 1; j < n && !evidence; j++) {
        if (!detail::names_port(low[j], port)) continue;
        if (!detail::starts_identity(low[j], port)) break;
        evidence = tok[j];
      }
      if (evidence) drop[i] = true;
    }

    std::string out;
    out.reserve(text.size());
    for (size_t i = 0; i < n; i++)
      if (!drop[i]) out += lines[i];
    return out;
  } catch (...) {
    return "[scrub error]";
  }
}

}  // namespace pod_isolation
