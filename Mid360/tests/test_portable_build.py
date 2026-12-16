"""Check the Vikit score on an x86-64 CPU without SSSE3."""
from pathlib import Path
import platform
import shutil
import subprocess
import tempfile
import unittest


PROJECT = Path(__file__).resolve().parents[1]


class PortableBuildTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("g++") and platform.machine().lower() in
                         ("x86_64", "amd64"), "x86-64 C++ compiler required")
    def test_patch_score_matches_contiguous_score_without_ssse3(self):
        source = r'''#include <vikit/patch_score.h>
int main() {
  alignas(16) uint8_t reference[64], packed[64], strided[128] = {};
  for (int y = 0; y < 8; ++y) {
    for (int x = 0; x < 8; ++x) {
      reference[y * 8 + x] = x + 2 * y;
      packed[y * 8 + x] = x * x + 3 * y + 7;
      strided[y * 16 + x] = packed[y * 8 + x];
    }
  }
  vk::patch_score::ZMSSD<4> score(reference);
  const int expected = score.computeScore(packed);
  return expected > 0 && score.computeScore(strided, 16) == expected ? 0 : 1;
}
'''
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            cpp = directory / "patch_score.cpp"
            executable = directory / "patch_score"
            cpp.write_text(source)
            subprocess.run(["g++", "-std=c++17", "-march=x86-64", "-mno-ssse3", "-mno-avx",
                            "-I", str(PROJECT / "third_party/rpg_vikit_rational_polynomial/vikit_common/include"),
                            str(cpp), "-o", str(executable)], check=True, capture_output=True)
            subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    unittest.main()
