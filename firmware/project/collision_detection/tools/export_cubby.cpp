#include <stdint.h>

#include <cstring>
#include <iostream>

#include "geometry.h"
#include "entry.h"
#include "octrees/mpinet_cubby_octree.h"

namespace {

const uint32_t kCubbyNodeCount = 1557;

uint32_t FloatBits(double source) {
  const float value = static_cast<float>(source);
  uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  return bits;
}

}  // namespace

int main() {
  std::cout << "CUBBY_TREE " << kCubbyNodeCount << '\n';
  for (uint32_t node_index = 0; node_index < kCubbyNodeCount; ++node_index) {
    const entry<double>& node = mpinet_cubby_octree[0][node_index];
    std::cout << "NODE " << node_index << ' ' << node.child_address << ' '
              << node.level;
    for (uint32_t child = 0; child < 8; ++child) {
      std::cout << ' ' << node.child_status[child];
    }
    for (uint32_t child = 0; child < 8; ++child) {
      for (uint32_t axis = 0; axis < 3; ++axis) {
        std::cout << ' ' << FloatBits(node.children_box[child].c[axis]);
      }
      for (uint32_t axis = 0; axis < 3; ++axis) {
        std::cout << ' ' << FloatBits(node.children_box[child].e[axis]);
      }
    }
    std::cout << '\n';
  }
  return 0;
}
