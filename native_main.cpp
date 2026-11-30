// Runs the exact same core.h on a PC (stdin/stdout) so the whole demo can be tested without hardware.
#include "esp32_node/core.h"
void emit(const char* l) { puts(l); fflush(stdout); }
int main() {
  static char line[512];
  while (fgets(line, sizeof line, stdin)) {
    size_t n = strlen(line);
    while (n && (line[n - 1] == '\n' || line[n - 1] == '\r')) line[--n] = 0;
    if (n) handleLine(line);
  }
  return 0;
}
