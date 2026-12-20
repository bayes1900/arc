#pragma once

#include <base/iarc.h>

namespace arc_test {

inline std::string urdfPath() {
#ifdef ARC_TEST_URDF_PATH
    return ARC_TEST_URDF_PATH;
#else
    const std::filesystem::path header(__FILE__);
    return (header.parent_path().parent_path().parent_path()
        / "bringup" / "urdf" / "ua_quad.urdf").string();
#endif
}

} // namespace arc_test
