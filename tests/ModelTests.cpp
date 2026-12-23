// SPDX-License-Identifier: Apache-2.0
import std;
import impactsim.core;
import impactsim.model;
import impactsim.testing;

using namespace impactsim;

int main() {
    testing::Suite suite("model");

    suite.test("every vehicle is a sound mesh with the mass of its specification", [&] {
        for (const VehicleKind kind : {VehicleKind::cityCar, VehicleKind::sedan, VehicleKind::suv, VehicleKind::van, VehicleKind::delorean}) {
            const VehicleSpec spec = vehicleSpec(kind);
            const Vehicle vehicle = buildVehicle(spec);
            const Mesh& mesh = vehicle.mesh;
            suite.check(mesh.nodes.size() > 1500 && mesh.triangles.size() > 3000, "a mesh fine enough to crumple");
            suite.near(mesh.totalMass(), spec.mass, 0.01 * spec.mass, "kerb mass");
            double shortest = 1e9;
            bool valid = true;
            for (const Triangle& triangle : mesh.triangles) {
                valid = valid && triangle.part < mesh.parts.size();
                for (const std::uint32_t node : triangle.nodes)
                    valid = valid && node < mesh.nodes.size();
                const Vec3& a = mesh.nodes[triangle.nodes[0]];
                const Vec3& b = mesh.nodes[triangle.nodes[1]];
                const Vec3& c = mesh.nodes[triangle.nodes[2]];
                const double area = 0.5 * length(cross(b - a, c - a));
                const double longest = std::max({length(b - a), length(c - b), length(a - c)});
                shortest = std::min(shortest, 2 * area / longest);
            }
            for (const Link& link : mesh.links)
                valid = valid && link.a < mesh.nodes.size() && link.b < mesh.nodes.size() && link.a != link.b && link.material < mesh.materials.size();
            suite.check(valid, "indices are in range");
            // The stable time step of an explicit solver follows the smallest height of a triangle.
            suite.check(shortest > 0.012, std::format("no sliver triangle in the {} (smallest height {:.4f} m)", spec.name, shortest));
            const auto [low, high] = mesh.bounds();
            suite.near(high.x - low.x, spec.length, 0.2, "length");
            suite.near(high.y - low.y, spec.width, 0.06, "width");
            suite.near(low.z, 0.0, 1e-6, "the tyres stand on the ground");
            const auto mass = mesh.lumpedMasses();
            suite.check(std::ranges::all_of(mass, [](double m) { return m > 0; }), "every node carries mass");
            suite.check(vehicle.seats.size() == 2 && vehicle.seats[0].hasSteeringWheel && vehicle.seats[0].hPoint.y > 0, "left-hand drive");
            suite.check(std::ranges::count_if(mesh.flags, [](std::uint8_t f) { return (f & nodeCabin) != 0; }) > 100, "a passenger cell to follow");
        }
    });

    suite.test("the DeLorean has its engine behind, its stainless panels and its own wheels", [&] {
        const VehicleSpec spec = vehicleSpec(VehicleKind::delorean);
        const Vehicle vehicle = buildVehicle(spec);
        const Mesh& mesh = vehicle.mesh;
        const auto has = [&](std::string_view partName) { return std::ranges::any_of(mesh.parts, [&](const Part& part) { return part.name == partName; }); };
        for (const std::string_view partName : {"gull-wing doors", "engine louvres", "roof T-bar", "bonnet", "engine cover", "front fascia", "rear fascia",
                                                "rubbing strip", "backbone", "rear rails", "headlamps", "tail lamps", "powertrain"})
            suite.check(has(partName), std::string(partName));
        suite.check(!has("rear doors") && !has("boot lid"), "no part of a saloon");
        const auto doors = std::ranges::find(mesh.parts, "gull-wing doors", &Part::name);
        suite.check(doors != mesh.parts.end() && doors->surface == Surface::stainless && mesh.materials[doors->material].name == "stainless steel 304",
                    "the doors are stainless");
        // The powertrain behind the rear axle puts most of the weight on it: 35 / 65 on the road.
        const auto mass = mesh.lumpedMasses();
        double total = 0, moment = 0, engineX = 0, engineMass = 0;
        const std::size_t powertrain = static_cast<std::size_t>(std::ranges::find(mesh.parts, "powertrain", &Part::name) - mesh.parts.begin());
        for (std::size_t i = 0; i < mesh.nodes.size(); ++i) {
            total += mass[i];
            moment += mass[i] * mesh.nodes[i].x;
        }
        for (const Triangle& triangle : mesh.triangles)
            if (triangle.part == powertrain)
                for (const std::uint32_t node : triangle.nodes) {
                    engineX += mesh.nodes[node].x;
                    engineMass += 1;
                }
        const double frontAxle = vehicle.wheelCentres[0].x, rearAxle = vehicle.wheelCentres[2].x;
        const double rearShare = (frontAxle - moment / total) / (frontAxle - rearAxle);
        suite.within(rearShare, 0.56, 0.70, std::format("share of the weight on the rear axle ({:.2f})", rearShare));
        suite.check(engineX / engineMass < rearAxle + 0.05, "the engine sits over and behind the rear axle");
        suite.near(vehicle.wheelCentres[0].z, 0.297, 1e-9, "front wheels of 14 inches");
        suite.near(vehicle.wheelCentres[2].z, 0.332, 1e-9, "rear wheels of 15 inches");
        suite.check(vehicle.seats[0].hPoint.z < 0.36, "seats close to the floor");
        const auto [low, high] = mesh.bounds();
        suite.near(high.z, 1.14, 0.04, "1.14 m to the roof");
    });

    suite.test("the body is symmetric about its centre plane", [&] {
        const Mesh mesh = buildVehicle(vehicleSpec(VehicleKind::sedan)).mesh;
        Vec3 sum;
        for (const Vec3& node : mesh.nodes)
            sum += node;
        suite.near(sum.y / static_cast<double>(mesh.nodes.size()), 0.0, 1e-6);
    });

    suite.test("distance to obstacles", [&] {
        Obstacle wall;
        wall.kind = ObstacleKind::rigidWall;
        wall.halfExtent = {0.5, 2, 1};
        wall.centre = {0.5, 0, 1};
        auto [d, n] = wall.distance({-0.25, 0.3, 0.5});
        suite.near(d, 0.25, 1e-12);
        suite.near(n.x, -1, 1e-12, "the face normal points at the vehicle");
        suite.near(wall.distance({0.1, 0, 0.5}).first, -0.1, 1e-12, "negative inside");
        suite.near(wall.faceNormal().x, -1, 1e-12);

        Obstacle pole;
        pole.kind = ObstacleKind::pole;
        pole.radius = 0.127;
        pole.centre = {0.127, 0, 1.2};
        pole.halfExtent = {0.127, 0.127, 1.2};
        suite.near(pole.distance({-0.3, 0, 0.5}).first, 0.3, 1e-12);
        suite.near(pole.distance({0.127, 0.5, 0.5}).second.y, 1, 1e-12);

        Obstacle barrier;
        barrier.kind = ObstacleKind::deformableBarrier;
        barrier.halfExtent = {0.45, 0.5, 0.325};
        barrier.crushDepth = 0.45;
        barrier.centre = {0.9, 0, 0.525};
        suite.near(barrier.envelopeDistance({-0.1, 0, 0.5}), 0.1, 1e-12, "the intact honeycomb face is at x = 0");
        suite.near(barrier.depthBehindFace({0.2, 0, 0.5}), 0.2, 1e-12);
        suite.check(barrier.faceCell({0.2, 0, 0.5}).has_value() && !barrier.faceCell({0.2, 0.7, 0.5}).has_value(), "cells cover the face only");
        const std::uint32_t cell = *barrier.faceCell({0.2, 0.31, 0.44});
        suite.near(length(barrier.cellCentre(cell) - Vec3{0, 0.31, 0.44}), 0, 0.06, "a point falls in the cell whose centre is nearest");
    });

    suite.test("every scenario starts with the vehicle just short of the obstacle", [&] {
        for (int i = 0; i < 6; ++i) {
            Scenario scenario = scenarioPreset(static_cast<ScenarioKind>(i));
            scenario.meshSize = 0.16;
            const Scene scene = buildScene(scenario);
            double nearest = 1e9;
            for (const Vec3& node : scene.vehicle.mesh.nodes)
                nearest = std::min(nearest, scene.obstacle.envelopeDistance(node));
            suite.near(nearest, 0.03, 2e-3, std::format("gap of {}", name(scenario.kind)));
            suite.check(scene.velocity.x > 5 && scenario.duration > 0.1);
            const Vec3 hip = scene.toWorld(scene.vehicle.seats[0].hPoint);
            const auto [low, high] = scene.vehicle.mesh.bounds();
            suite.check(hip.x > low.x && hip.x < high.x && hip.y > low.y && hip.y < high.y, "the driver sits inside the placed vehicle");
        }
        const Scene offset = buildScene(scenarioPreset(ScenarioKind::offsetDeformable));
        const double width = offset.vehicle.spec.width;
        suite.near(offset.obstacle.centre.y - offset.obstacle.halfExtent.y, width / 2 - 0.4 * width, 1e-9, "40 % of the width overlaps, on the driver's side");
    });

    suite.test("OBJ export lists every node and triangle", [&] {
        VehicleSpec spec = vehicleSpec(VehicleKind::cityCar);
        spec.meshSize = 0.2;
        const Mesh mesh = buildVehicle(spec).mesh;
        const std::string text = toWavefrontObj(mesh);
        suite.check(static_cast<std::size_t>(std::ranges::count(text, 'v')) >= mesh.nodes.size());
        suite.check(text.contains("g windscreen") && text.contains("g front_rails"));
    });

    return suite.result();
}
