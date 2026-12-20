#include <base/iarc.h>
#include <manipulation/core/robotmodel.h>

namespace {

class UrdfModelDump {
public:
    static void printVec3(const arc::Vec3d& value) {
        std::cout << "[" << value[0] << "," << value[1] << "," << value[2] << "]";
    }
    static void printMat3(const arc::Mat3d& value) {
        std::cout << "[";
        for (int row = 0; row < 3; ++ row) {
            for (int col = 0; col < 3; ++ col) {
                if (row > 0 || col > 0) {
                    std::cout << ",";
                }
                std::cout << value(row, col);
            }
        }
        std::cout << "]";
    }
    static void printComJacobian(const Eigen::Matrix<double, 3, 4>& value) {
        std::cout << "[";
        for (int row = 0; row < 3; ++ row) {
            for (int col = 0; col < 4; ++ col) {
                if (row > 0 || col > 0) {
                    std::cout << ",";
                }
                std::cout << value(row, col);
            }
        }
        std::cout << "]";
    }
    static void printBody(
        const arc::WholeBodyParameters& body,
        const Eigen::Matrix<double, 3, 4>& comJacobian
    ) {
        std::cout << "{\"mass\":" << body.mass << ",\"com\":";
        printVec3(body.com);
        std::cout << ",\"inertia\":";
        printMat3(body.inertia);
        std::cout << ",\"com_jacobian\":";
        printComJacobian(comJacobian);
        std::cout << "}";
    }
    static void run(const std::string& urdfPath) {
        const arc::RobotModel kinematics(urdfPath);
        const arc::RobotModel& model = kinematics;
        const arc::Vec4d home(0.0, 1.4, 1.3, 1.4);
        const Eigen::Isometry3d ee = model.baseToEe(home);
        const arc::Vec4d joint(0.1, 1.2, 1.1, 1.3);
        std::cout << std::setprecision(15);
        std::cout << "{\"ee_home\":";
        printVec3(ee.translation());
        std::cout << ",\"rotors\":[";
        for (size_t i = 0; i < model.rotors().size(); ++ i) {
            const arc::RotorParams& rotor = model.rotors()[i];
            if (i > 0) {
                std::cout << ",";
            }
            std::cout << "{\"name\":\"" << rotor.name << "\",\"position\":";
            printVec3(rotor.position);
            std::cout << ",\"axis\":";
            printVec3(rotor.axis);
            std::cout << ",\"km\":" << rotor.km
                      << ",\"max_thrust\":" << rotor.maxThrust << "}";
        }
        std::cout << "],\"arm_links\":[";
        const std::array<arc::ArmLinkInertia, 4> links = model.armLinkInertias();
        for (size_t i = 0; i < links.size(); ++ i) {
            if (i > 0) {
                std::cout << ",";
            }
            std::cout << "{\"mass\":" << links[i].mass << ",\"com\":";
            printVec3(links[i].com);
            std::cout << ",\"inertia\":";
            printMat3(links[i].inertia);
            std::cout << "}";
        }
        std::cout << "],\"unloaded\":";
        printBody(
            kinematics.wholeBodyParameters(joint, 0.0),
            kinematics.wholeBodyComJacobian(joint, 0.0));
        std::cout << ",\"loaded\":";
        printBody(
            kinematics.wholeBodyParameters(joint, 0.2),
            kinematics.wholeBodyComJacobian(joint, 0.2));
        std::cout << "}" << std::endl;
    }
};

} // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "usage: urdf_model_dump <urdf-path>" << std::endl;
        return 1;
    }
    UrdfModelDump::run(argv[1]);
    return 0;
}
