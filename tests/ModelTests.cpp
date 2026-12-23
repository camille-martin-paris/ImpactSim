// SPDX-License-Identifier: Apache-2.0
import std;
import impactsim.core;
import impactsim.model;
import impactsim.testing;

using namespace impactsim;

int main() {
    testing::Suite suite("model");

    suite.test("every vehicle is a sound mesh with the mass of its specification", [&] {
        for (const VehicleKind kind : {VehicleKind::cityCar, VehicleKind::sedan, VehicleKind::suv, VehicleKind::van}) {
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
            suite.check(vehicle.seats.size() == 4 && vehicle.seats[0].hasSteeringWheel && vehicle.seats[0].hPoint.y > 0, "left-hand drive");
            suite.check(vehicle.seats[2].row == 1 && vehicle.seats[3].row == 1 && vehicle.seats[2].hPoint.y > 0 && vehicle.seats[3].hPoint.y < 0 &&
                            vehicle.seats[2].hPoint.x < vehicle.seats[0].hPoint.x - 0.7 && -vehicle.seats[2].hPoint.x < spec.roofEnd,
                        "a rear bench under the roof, behind the front seats");
            suite.check(std::ranges::count_if(mesh.flags, [](std::uint8_t f) { return (f & nodeCabin) != 0; }) > 100, "a passenger cell to follow");
        }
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

    suite.test("the glazing is made of panes: a laminated windscreen and tempered windows", [&] {
        for (int kind = 0; kind < 4; ++kind) {
            VehicleSpec spec = vehicleSpec(static_cast<VehicleKind>(kind));
            spec.meshSize = 0.15;
            const Vehicle vehicle = buildVehicle(spec);
            std::size_t glass = 0, inPanes = 0;
            for (const Triangle& triangle : vehicle.mesh.triangles)
                glass += vehicle.mesh.parts[triangle.part].kind == PartKind::glass;
            bool windscreen = false, sides = true;
            for (const Pane& pane : vehicle.panes) {
                inPanes += pane.triangles.size();
                windscreen = windscreen || (pane.kind == PaneKind::windscreen && pane.laminated);
                const Material& material = vehicle.mesh.materials[vehicle.mesh.parts[vehicle.mesh.triangles[pane.triangles.front()].part].material];
                sides = sides && material.brittle && (pane.laminated == (pane.kind == PaneKind::windscreen));
            }
            suite.check(windscreen && sides, std::format("{}: one laminated windscreen, the rest tempered", spec.name));
            suite.check(glass > 0 && glass == inPanes, std::format("every element of glass belongs to a pane ({} of {})", inPanes, glass));
        }
    });

    return suite.result();
}
