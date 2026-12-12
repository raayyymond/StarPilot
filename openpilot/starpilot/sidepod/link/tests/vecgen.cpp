// vecgen: regenerate the golden vectors. `vecgen <dir>` writes <dir>/NN_<msg>.bin, <dir>/NN_<msg>.json and
// <dir>/index.txt from tests/vecsrc.inc. Output is deterministic (byte-stable across runs and machines).
#include <ctype.h>
#include <stdio.h>

#include <string>
#include <vector>

#include "veccodec.hpp"

static const char* kSources[] = {
#include "vecsrc.inc"
};

static bool write_file(const std::string& path, const void* data, size_t n) {
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) { fprintf(stderr, "cannot write %s\n", path.c_str()); return false; }
    const bool ok = fwrite(data, 1, n, f) == n;
    fclose(f);
    return ok;
}

int main(int argc, char** argv) {
    if (argc != 2) { fprintf(stderr, "usage: vecgen <outdir>\n"); return 2; }
    const std::string dir = argv[1];
    std::string index;
    int rc = 0;
    int n = 0;
    for (const char* src : kSources) {
        pljson::Value spec;
        std::string err;
        if (!pljson::parse(src, &spec, &err)) { fprintf(stderr, "vector %d: JSON: %s\n", n, err.c_str()); return 1; }
        std::vector<uint8_t> wire;
        if (!plvec::encode_frame(spec, &wire, &err)) { fprintf(stderr, "vector %d: encode: %s\n", n, err.c_str()); return 1; }
        pljson::Value canon;
        if (!plvec::decode_frame(wire.data(), wire.size(), &canon, &err)) { fprintf(stderr, "vector %d: decode: %s\n", n, err.c_str()); return 1; }
        // the canonical form must encode back to the same bytes
        std::vector<uint8_t> again;
        if (!plvec::encode_frame(canon, &again, &err) || again != wire) { fprintf(stderr, "vector %d: canonical form does not round-trip\n", n); return 1; }
        std::string name = spec.get("msg")->s;
        for (auto& c : name) c = static_cast<char>(tolower(static_cast<unsigned char>(c)));
        char base[96];
        snprintf(base, sizeof base, "%02d_%s", n + 1, name.c_str());
        const std::string text = pljson::to_string(canon);
        if (!write_file(dir + "/" + base + ".bin", wire.data(), wire.size()) || !write_file(dir + "/" + base + ".json", text.data(), text.size())) rc = 1;
        index += std::string(base) + "\n";
        n++;
    }
    if (n != static_cast<int>(plvec::kNumDescs)) { fprintf(stderr, "expected one vector per message type (%zu), have %d\n", plvec::kNumDescs, n); rc = 1; }
    if (!write_file(dir + "/index.txt", index.data(), index.size())) rc = 1;
    printf("vecgen: %d vectors written to %s\n", n, dir.c_str());
    return rc;
}
