#include "proj_menu.h"

#include "collision_detection/collision_bench.h"
#include "collision_detection/collision_pair_test.h"
#include "menu.h"

namespace {

const MenuItem kProjectItems[] = {
    MENU_ITEM('f', "Phase F OBB-AABB hardware test", collision_pair_test),
    MENU_ITEM('g', "Phase G-I scaled traversal test", collision_phase_gh_test),
    MENU_ITEM('c', "Full Cubby accelerator benchmark", collision_bench),
    MENU_END,
};

const Menu kProjectMenu = {
    "Collision Accelerator",
    "collision",
    kProjectItems,
};

}  // namespace

void project_menu_run(void) { menu_run(&kProjectMenu); }
