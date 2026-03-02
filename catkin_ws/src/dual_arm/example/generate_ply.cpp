/*
 * This file is part of the m2a project.
 * https://gitlab.lrz.de/AM/m2a
 */

#include "broccoli/geometry/CGMeshTools.hpp"
#include "broccoli/geometry/ssv/SSVScene.hpp"
#include "broccoli/io/ply/PLYFileConverter.hpp"
#include <iostream>

//! Struct containing the properties of a SSV line element.
struct SSVLineElementData {
    std::string m_name;
    double m_radius;
    double m_length;
};

//! Main execution function to generate the *.ply files.
int main()
{
    // File path to store the *.ply files.
    const std::string filePath = "/home/victor/Desktop/m2a/catkin_ws/src/dual_arm/models/robot_ssv";
    // Safety distance of the SSV elements.
    const double safetyDistance = 0.03;
    // Vector of line elements for which a .ply mesh will be created
    const std::vector<SSVLineElementData> lineElements{ { "link0", 0.06, 0.03 }, { "link1", 0.06, 0.283 },
        { "link2", 0.06, 0.12 }, { "link3", 0.06, 0.15 }, { "link4", 0.06, 0.12 }, { "link5", 0.06, 0.1 },
        { "link5-1", 0.025, 0.14 }, { "link6", 0.05, 0.08 }, { "link7", 0.04, 0.14 }, { "link8", 0.03, 0.01 },
        { "hand", 0.04, 0.1 }, { "hand-1", 0.02, 0.1 } };
    // Generate the *.ply files.
    for (const auto& lineElement : lineElements) {
        // Create a SSVLineElement centered in the origin of the world frame and with the z-axis aligned.
        broccoli::geometry::SSVLineElement ssvLineElement(Eigen::Vector3d(0, 0, -lineElement.m_length / 2),
            Eigen::Vector3d(0, 0, lineElement.m_length / 2), lineElement.m_radius + safetyDistance);
        std::cout << "Validity of " << lineElement.m_name << " is: " << ssvLineElement.isValid() << std::endl;
        // Generate .ply file containg a mesh of the SSVLineElement object
        broccoli::geometry::CGMesh mesh = ssvLineElement.createMesh(100);
        broccoli::io::PLYFile plyFile;
        broccoli::io::PLYFileConverter::convert(mesh, plyFile);
        plyFile.writeFile(filePath + lineElement.m_name + ".ply", broccoli::io::PLYFormat::Type::BINARY_LITTLE_ENDIAN);
    };
}
