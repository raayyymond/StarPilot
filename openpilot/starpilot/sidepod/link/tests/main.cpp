// Test runner main: runs every registered TEST (optionally only those whose name contains argv[1]).
#include <stdio.h>
#include <string.h>

#include "test.hpp"

int main(int argc, char** argv) {
    int ran = 0;
    for (const auto& c : pltest::registry()) {
        if (argc > 1 && !strstr(c.name, argv[1])) continue;
        const int before = pltest::failures();
        c.fn();
        ran++;
        printf("%s %s\n", pltest::failures() == before ? "ok  " : "FAIL", c.name);
    }
    printf("SUMMARY: %d tests, %d checks, %d failures\n", ran, pltest::checks(), pltest::failures());
    return pltest::failures() ? 1 : 0;
}
