import javafx.animation.AnimationTimer;
import javafx.application.Application;
import javafx.scene.*;
import javafx.scene.input.KeyCode;
import javafx.scene.paint.Color;
import javafx.scene.paint.PhongMaterial;
import javafx.scene.shape.Box;
import javafx.scene.shape.CullFace;
import javafx.scene.shape.Sphere;
import javafx.scene.transform.Rotate;
import javafx.stage.Stage;
import javafx.scene.image.Image;

import java.util.*;

public class NBody3D extends Application {

    static final double G = 1.0;
    static final double DT = 0.01;
    static final double SCALE = 150;

    List<Body> bodies = new ArrayList<>();
    Deque<Snapshot> history = new ArrayDeque<>();

    Group world = new Group();
    PerspectiveCamera camera = new PerspectiveCamera(true);

    double anchorX, anchorY;
    double angleX = 20;
    double angleY = 30;

    Box skybox;
    Rotate skyboxRotateY = new Rotate(0, Rotate.Y_AXIS);
    Rotate skyboxRotateX = new Rotate(0, Rotate.X_AXIS);

    boolean paused = false;
    boolean rewinding = false;
    boolean stepForward = false;

    XYZGrid grid; // Keep a reference to the grid

    @Override
    public void start(Stage stage) {

        initBodies();
        for (Body b : bodies) {
            world.getChildren().addAll(b.sphere, b.trailGroup);
        }

        grid = new XYZGrid(1500, 10);
        world.getChildren().add(grid.getGroup());

        PointLight light = new PointLight(Color.WHITE);
        light.setTranslateZ(-500);
        AmbientLight ambient = new AmbientLight(Color.color(0.25, 0.25, 0.25));

        skybox = createSkybox();
        skybox.getTransforms().addAll(skyboxRotateX, skyboxRotateY);

        Group root = new Group(skybox, world, light, ambient);

        camera.setTranslateZ(-1500); // distance back
        camera.setTranslateX(0);  // offset to positive octant
        camera.setTranslateY(0);  // offset to positive octant

// Initial world rotation so we see all 3 axes (45°)
        angleX = 20; // approx arctan(sqrt(1/2)) for 45° to Y-Z plane
        angleY = 25;     // rotate around Y to face X-Z diagonal
        world.getTransforms().setAll(
                new Rotate(angleX, Rotate.X_AXIS),
                new Rotate(angleY, Rotate.Y_AXIS)
        );

        camera.setNearClip(10);
        camera.setFarClip(100000);

        Scene scene = new Scene(root, 1440, 900, true);
        scene.setFill(Color.BLACK);
        scene.setCamera(camera);

        enableMouseControl(scene);

        scene.setOnKeyPressed(e -> {
            if (e.getCode() == KeyCode.SPACE) paused = !paused;
            if (e.getCode() == KeyCode.R) {
                rewinding = true;
                paused = true;
            }
            if (e.getCode() == KeyCode.F) {
                stepForward = true;
                paused = true;
            }
            if (e.getCode() == KeyCode.Z) { // Reset scene on Z
                resetScene();
            }
        });

        scene.setOnKeyReleased(e -> {
            if (e.getCode() == KeyCode.R) rewinding = false;
        });

        new AnimationTimer() {
            @Override
            public void handle(long now) {

                if (!paused && !rewinding) {
                    saveSnapshot();
                    stepPhysics();
                }

                if (rewinding) rewindStep();

                if (stepForward) {
                    saveSnapshot();
                    stepPhysics();
                    stepForward = false;
                }

                updateGraphics();

                skybox.setTranslateX(camera.getTranslateX());
                skybox.setTranslateY(camera.getTranslateY());
                skybox.setTranslateZ(camera.getTranslateZ());

                skyboxRotateY.setAngle(skyboxRotateY.getAngle() + 0.02);
                skyboxRotateX.setAngle(skyboxRotateX.getAngle() + 0.005);

                for (Body b : bodies) b.updateTrail();
            }
        }.start();

        stage.setTitle("3D N-Body Simulation (Rewind + Step + Reset with Z)");
        stage.setScene(scene);
        stage.show();
    }

    // ================= RESET SCENE =================
    void resetScene() {
        // Reset bodies
        initBodies();

        // Clear world children
        world.getChildren().clear();

        // Re-add bodies and trails
        for (Body b : bodies) {
            world.getChildren().addAll(b.sphere, b.trailGroup);
        }

        // Re-add grid
        world.getChildren().add(grid.getGroup());

        // Clear history
        history.clear();

        // Reset camera
        camera.setTranslateX(0);
        camera.setTranslateY(0);
        camera.setTranslateZ(-1500);

        angleX = 20;
        angleY = 25;
        world.getTransforms().setAll(
                new Rotate(angleX, Rotate.X_AXIS),
                new Rotate(angleY, Rotate.Y_AXIS)
        );
        world.getTransforms().setAll(new Rotate(angleX, Rotate.X_AXIS), new Rotate(angleY, Rotate.Y_AXIS));
    }

    // ================= REWIND SYSTEM =================

    void saveSnapshot() {
        List<Vec3> pos = new ArrayList<>();
        List<Vec3> vel = new ArrayList<>();

        for (Body b : bodies) {
            pos.add(new Vec3(b.pos.x, b.pos.y, b.pos.z));
            vel.add(new Vec3(b.vel.x, b.vel.y, b.vel.z));
        }

        history.push(new Snapshot(pos, vel));

        if (history.size() > 5000) history.removeLast();
    }

    void rewindStep() {
        if (history.isEmpty()) return;

        Snapshot s = history.pop();
        for (int i = 0; i < bodies.size(); i++) {
            bodies.get(i).pos = s.positions.get(i);
            bodies.get(i).vel = s.velocities.get(i);
        }
    }

    static class Snapshot {
        List<Vec3> positions;
        List<Vec3> velocities;

        Snapshot(List<Vec3> p, List<Vec3> v) {
            positions = p;
            velocities = v;
        }
    }

    // ================= PHYSICS =================

    void stepPhysics() {
        for (Body b : bodies) b.acc = new Vec3(0, 0, 0);

        for (int i = 0; i < bodies.size(); i++) {
            for (int j = i + 1; j < bodies.size(); j++) {
                Body a = bodies.get(i);
                Body b = bodies.get(j);

                Vec3 r = b.pos.sub(a.pos);
                double dist = r.mag() + 1e-4;
                double inv = 1.0 / (dist * dist * dist);

                Vec3 force = r.mul(G * inv);
                a.acc = a.acc.add(force.mul(b.mass));
                b.acc = b.acc.sub(force.mul(a.mass));
            }
        }

        for (Body b : bodies) {
            b.vel = b.vel.add(b.acc.mul(DT * 0.5));
            b.pos = b.pos.add(b.vel.mul(DT));
        }

        for (Body b : bodies) b.acc = new Vec3(0, 0, 0);

        for (int i = 0; i < bodies.size(); i++) {
            for (int j = i + 1; j < bodies.size(); j++) {
                Body a = bodies.get(i);
                Body b = bodies.get(j);

                Vec3 r = b.pos.sub(a.pos);
                double dist = r.mag() + 1e-4;
                double inv = 1.0 / (dist * dist * dist);

                Vec3 force = r.mul(G * inv);
                a.acc = a.acc.add(force.mul(b.mass));
                b.acc = b.acc.sub(force.mul(a.mass));
            }
        }

        for (Body b : bodies) b.vel = b.vel.add(b.acc.mul(DT * 0.5));
    }

    // ================= GRAPHICS =================

    void updateGraphics() {
        for (Body b : bodies) {
            b.sphere.setTranslateX(b.pos.x * SCALE);
            b.sphere.setTranslateY(b.pos.y * SCALE);
            b.sphere.setTranslateZ(b.pos.z * SCALE);
        }
    }

    // ================= CAMERA =================

    void enableMouseControl(Scene scene) {
        final boolean[] rightDragging = {false};
        final boolean[] leftDragging = {false};

        scene.setOnMousePressed(e -> {
            anchorX = e.getSceneX();
            anchorY = e.getSceneY();
            rightDragging[0] = e.isSecondaryButtonDown();
            leftDragging[0] = e.isPrimaryButtonDown();
        });

        scene.setOnMouseReleased(e -> {
            rightDragging[0] = false;
            leftDragging[0] = false;
        });

        scene.setOnMouseDragged(e -> {
            double dx = e.getSceneX() - anchorX;
            double dy = e.getSceneY() - anchorY;

            if (rightDragging[0]) {
                angleY += dx * 0.3;
                angleX -= dy * 0.3;
                world.getTransforms().setAll(
                        new Rotate(angleX, Rotate.X_AXIS),
                        new Rotate(angleY, Rotate.Y_AXIS)
                );
            }

            if (leftDragging[0]) {
                camera.setTranslateX(camera.getTranslateX() - dx);
                camera.setTranslateY(camera.getTranslateY() - dy);
            }

            anchorX = e.getSceneX();
            anchorY = e.getSceneY();
        });

        scene.setOnScroll(e -> {
            double delta = e.getDeltaY();
            camera.setTranslateZ(camera.getTranslateZ() + delta * 1.2);
            if (camera.getTranslateZ() > -300) camera.setTranslateZ(-300);
            if (camera.getTranslateZ() < -60000) camera.setTranslateZ(-60000);
        });
    }

    // ================= INIT =================

    void initBodies() {
        bodies.clear();
        bodies.add(new Body(1.0, 8, new Vec3(-0.3, 0, 0.1), new Vec3(0, 1.2, 0), Color.RED));
        bodies.add(new Body(1.0, 5, new Vec3(0.3, 0, -0.1), new Vec3(0, -1.2, 0), Color.BLUE));
        bodies.add(new Body(2.0, 12, new Vec3(0, 2.0, 0.2), new Vec3(-0.7, 0, 0.2), Color.GREEN));
        bodies.add(new Body(5.0, 20, new Vec3(0, -6.0, -0.3), new Vec3(0.35, 0, 0), Color.YELLOW));
    }

    public static void main(String[] args) { launch(args); }

    // ================= SUPPORT =================

    static class Vec3 {
        double x, y, z;
        Vec3(double x, double y, double z) { this.x = x; this.y = y; this.z = z; }
        Vec3 add(Vec3 v) { return new Vec3(x + v.x, y + v.y, z + v.z); }
        Vec3 sub(Vec3 v) { return new Vec3(x - v.x, y - v.y, z - v.z); }
        Vec3 mul(double s) { return new Vec3(x * s, y * s, z * s); }
        double mag() { return Math.sqrt(x * x + y * y + z * z); }
    }

    static class Body {
        double mass;
        Vec3 pos, vel, acc;
        Sphere sphere;
        List<Sphere> trailSpheres = new ArrayList<>();
        Group trailGroup = new Group();

        Body(double mass, double radius, Vec3 pos, Vec3 vel, Color color) {
            this.mass = mass;
            this.pos = pos;
            this.vel = vel;
            this.acc = new Vec3(0, 0, 0);
            sphere = new Sphere(radius);
            sphere.setMaterial(new PhongMaterial(color));
        }

        void updateTrail() {
            double r = sphere.getRadius() / 8.0;
            Sphere t = new Sphere(r);
            t.setMaterial(new PhongMaterial(((PhongMaterial) sphere.getMaterial()).getDiffuseColor()));
            t.setTranslateX(pos.x * SCALE);
            t.setTranslateY(pos.y * SCALE);
            t.setTranslateZ(pos.z * SCALE);
            trailGroup.getChildren().add(t);
            trailSpheres.add(t);

            if (trailSpheres.size() > 300) {
                trailGroup.getChildren().remove(0);
                trailSpheres.remove(0);
            }
        }
    }

    // ================= GRID =================

    static class XYZGrid {
        Group gridGroup = new Group();

        XYZGrid(double size, int divisions) {
            double step = size / divisions;

            Color interior = Color.rgb(80, 80, 80, 0.3);
            Color border = Color.rgb(140, 140, 140, 0.6);

            for (int i = -divisions / 2; i <= divisions / 2; i++) {
                double c = i * step;
                boolean isBorder = (i == -divisions / 2 || i == divisions / 2);

                double thin = 0.6;
                double thick = 2.0;

                Color color = isBorder ? border : interior;
                double thickness = isBorder ? thick : thin;

                gridGroup.getChildren().addAll(
                        createLine(-size / 2, c, 0, size / 2, c, 0, color, thickness),
                        createLine(c, -size / 2, 0, c, size / 2, 0, color, thickness),

                        createLine(-size / 2, 0, c, size / 2, 0, c, color, thickness),
                        createLine(c, 0, -size / 2, c, 0, size / 2, color, thickness),

                        createLine(0, -size / 2, c, 0, size / 2, c, color, thickness),
                        createLine(0, c, -size / 2, 0, c, size / 2, color, thickness)
                );
            }

            double axis = size;

            gridGroup.getChildren().addAll(
                    createLine(0, 0, 0, axis/2, 0, 0, Color.RED, 3.5),
                    createLine(0, 0, 0, 0, -axis/2, 0, Color.GREEN, 3.5),
                    createLine(0, 0, 0, 0, 0, -axis/2, Color.BLUE, 3.5)
            );
        }

        Box createLine(double x1, double y1, double z1,
                       double x2, double y2, double z2,
                       Color color, double thickness) {

            double dx = x2 - x1, dy = y2 - y1, dz = z2 - z1;
            double length = Math.sqrt(dx * dx + dy * dy + dz * dz);

            Box line;
            if (dx != 0) line = new Box(length, thickness, thickness);
            else if (dy != 0) line = new Box(thickness, length, thickness);
            else line = new Box(thickness, thickness, length);

            line.setMaterial(new PhongMaterial(color));
            line.setTranslateX((x1 + x2) / 2);
            line.setTranslateY((y1 + y2) / 2);
            line.setTranslateZ((z1 + z2) / 2);
            return line;
        }

        Group getGroup() { return gridGroup; }
    }

    Box createSkybox() {
        Box box = new Box(60000, 60000, 60000);
        PhongMaterial mat = new PhongMaterial();
        Image img = new Image(getClass().getResource("/skybox.jpg").toExternalForm());
        mat.setDiffuseMap(img);
        mat.setSelfIlluminationMap(img);
        box.setMaterial(mat);
        box.setCullFace(CullFace.FRONT);
        return box;
    }
}
