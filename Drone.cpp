/*******************************************************************
Drone.cpp

  Controls:
    W / S : move forward / backward
    A / D : move left / right
    R / F : move up / down
    Q / E : rotate left / right
    Space : turn propellers on/ off
    F1 : reset drone
    Z / X : open / close grippers
    G : grab package
    L : laser scan package
    V : release package
********************************************************************/
#include "raylib.h"
#include "raymath.h"
#include <vector>

// ------------------------- simple lighting shader -------------------------
static const char* lightingVs = R"(
#version 330

in vec3 vertexPosition;
in vec2 vertexTexCoord;
in vec3 vertexNormal;
in vec4 vertexColor;

uniform mat4 mvp;
uniform mat4 matModel;

out vec3 fragPos;
out vec3 fragNormal;
out vec4 fragColor;
out vec2 uv;

void main()
{
    vec4 worldPos = matModel * vec4(vertexPosition, 1.0);
    fragPos = worldPos.xyz;

    // Correct normal transform for non-uniform scaling
    fragNormal = mat3(transpose(inverse(matModel))) * vertexNormal;

    fragColor = vertexColor;
    uv = vertexTexCoord;
    gl_Position = mvp * vec4(vertexPosition, 1.0);
}
)";

static const char* lightingFs = R"(
#version 330

in vec3 fragPos;
in vec3 fragNormal;
in vec4 fragColor;
in vec2 uv;

out vec4 finalColor;

uniform vec3 lightPos;
uniform vec3 viewPos;
uniform vec4 baseColor;

uniform float ambientStrength;
uniform float specularStrength;
uniform float shininess;

uniform sampler2D texture0;

// laser scan
uniform int laser;
uniform float scan;
uniform vec3 packageMin;
uniform vec3 packageMax;
uniform vec2 scanAxis;

void main()
{
    vec3 N = normalize(fragNormal);
    vec3 L = normalize(lightPos - fragPos);
    vec3 V = normalize(viewPos - fragPos);
    vec3 R = reflect(-L, N);

    // Combine texture with base color
    vec4 surface = texture(texture0, uv) * baseColor;

    // Ambient
    vec3 ambient = ambientStrength * surface.rgb;

    // Diffuse
    float diff = max(dot(N, L), 0.0);
    vec3 diffuse = diff * surface.rgb;

    // Specular
    float spec = 0.0;
    if (diff > 0.0)
    {
        spec = pow(max(dot(V, R), 0.0), shininess);
    }
    vec3 specular = specularStrength * spec * vec3(1.0, 1.0, 1.0);

    vec3 result = ambient + diffuse + specular;

    // Laser scanner
    if (laser == 1) {
        bool onTop = 
            abs(fragPos.y - packageMax.y) < 0.001 &&
            fragPos.x >= packageMin.x && fragPos.x <= packageMax.x &&
            fragPos.z >= packageMin.z && fragPos.z <= packageMax.z;

        if (onTop) {
        vec2 center = (packageMin.xz + packageMax.xz) / 2.0;
        vec2 halfSize = (packageMax.xz - packageMin.xz) / 2.0;

        float extent = dot(abs(scanAxis), halfSize);
        float laserX = mix(-extent, extent, scan);
        float fragmentX = dot(fragPos.xz - center, scanAxis);
        float distance = abs(fragmentX - laserX);

        // bright core + soft red falloff
        float core = 1.0 - smoothstep(0.0, 0.025, distance);
        float glow = 1.0 - smoothstep(0.0, 0.12, distance);
        result = mix(result, vec3(1.0, 0.0, 0.0), glow * 0.7);
        result = mix(result, vec3(1.0, 0.8, 0.8), core);
        }
    }

    finalColor = vec4(result, surface.a) * fragColor;
}
)";

// ------------------------- angles -------------------------
float armDeg = 45.0f;
float armDeg2 = 135.0f;  

// ------------------------- dimensions -------------------------
static float body_width = 5.5f;
static float body_height = 1.0f;
static float body_depth = 2.8f;

static float arm_width = 3.6f;
static float arm_height = 0.30f;
static float arm_depth = 0.42f;

static float motor_radius = 0.72f;
static float motor_height = 0.60f;

static float shaft_radius = 0.22f;
static float shaft_height = 0.72f;

static float hub_radius = 0.36f;
static float hub_height = 0.24f;

static float blade_width = 0.24f;
static float blade_length = 2.4f;
static float blade_height = 0.12f;

static float leg_width = 0.24f;
static float leg_height = 1.6f;
static float leg_depth = 0.24f;

static float skid_width = 0.36f;
static float skid_height = 0.24f;
static float skid_depth = 3.6;

static float gripper_width = 0.12f;
static float gripper_height = 1.6f;
static float gripper_depth = 3.6f;

static float gripper_min = 0.5f;
static float gripper_max = 4.0f;
static float gripper_speed = 2.0f;

// build matrix = S * R * T 
static Matrix TRS(const Vector3& t, const Vector3& axis, float angleRad, const Vector3& s)
{
    Matrix T = MatrixTranslate(t.x, t.y, t.z);
    Matrix R = MatrixRotate(axis, angleRad);
    Matrix S = MatrixScale(s.x, s.y, s.z);
    return MatrixMultiply(MatrixMultiply(S, R), T);
}

// childWorld = parentWorld * childLocal, raylib MatrixMultiply order
static Matrix ParentChild(const Matrix& parentWorld, const Matrix& childLocal)
{
    return MatrixMultiply(childLocal, parentWorld);
}

// draw model using a full world matrix + shader base color uniform
static void DrawModelWithWorldMatrix(Model& model, const Matrix& world, Shader shader, Color tint = WHITE)
{
    Matrix prev = model.transform;
    model.transform = world;

    float color[4] =
    {
        tint.r / 255.0f,
        tint.g / 255.0f,
        tint.b / 255.0f,
        tint.a / 255.0f
    };

    int baseColorLoc = GetShaderLocation(shader, "baseColor");
    SetShaderValue(shader, baseColorLoc, color, SHADER_UNIFORM_VEC4);

    DrawModel(model, Vector3{ 0.0f, 0.0f, 0.0f }, 1.0f, WHITE);

    model.transform = prev;
}

// calculate object's bounding box
static BoundingBox MakeBox(Vector3 position, Vector3 size) {
    Vector3 half = Vector3Scale(size, 0.5f);

    return BoundingBox{
        Vector3Subtract(position, half),
        Vector3Add(position, half)
    };
}

// changes bounding box when object transforms
static BoundingBox TransformBox(Vector3 position, Vector3 size, Matrix world) {
    
    BoundingBox local = MakeBox(position, size);

    Vector3 first = Vector3Transform(local.min, world);

    BoundingBox result = {first, first};

    for (int x = 0; x < 2; x++) {
        for (int y = 0; y < 2; y++) {
            for (int z = 0; z < 2; z++) {
                Vector3 p = {
                    x ? local.max.x : local.min.x,
                    y ? local.max.y : local.min.y,
                    z ? local.max.z : local.min.z
                };

                p = Vector3Transform(p, world);

                result.min = Vector3Min(result.min, p);
                result.max = Vector3Max(result.max, p);
            }
        }
    }

    return result;
}

// struct Drone
struct Drone
{
    float yaw = -90.0f * DEG2RAD;
    float pitch = 0.0f;
    float roll = 0.0f;

    Vector3 position{ -5.0f, -4.0f, 0.0f };

    float propellerDeg = 0.0f;
    bool animate = false;

    float gripperOpen = 4.0f;
};

// build drone's world matrix
static Matrix GetDroneFrame(const Drone& drone) {
    Matrix translation = MatrixTranslate (
            drone.position.x,
            drone.position.y,
            drone.position.z
        );

    Matrix yaw = MatrixRotateY(drone.yaw);
    Matrix pitch = MatrixRotateX(drone.pitch);
    Matrix roll = MatrixRotateZ(drone.roll);

    Matrix rotation = MatrixMultiply(
                MatrixMultiply(roll, pitch), yaw
    );

    return MatrixMultiply(rotation, translation);
}


// struct Package
struct Package {
    Vector3 position;
    Vector3 size;
    Matrix world;
    bool delivered;
};

// handle package delivery
static int curPackage = -1;
static int heldPackage = -1;
static Matrix heldLocal;

static int dropPackage = -1;
static float dropTargetY = 0.0f;
static const float dropSpeed = 5.0f;

// handle scan
static int scan = -1;
static float curScan = 0.0f;

// detect package
static int DetectPackage(const Drone& drone, Package packages[]) {

    if (heldPackage != -1) return -1;
    Matrix droneWorld = MatrixInvert(GetDroneFrame(drone));

    for (int n = 0; n < 6; n++) {

        if(n == dropPackage || packages[n].delivered) continue;

        // check package position relative to drone
        BoundingBox box = TransformBox(packages[n].position,packages[n].size,droneWorld);

        // checks if package fits inside grippers
        bool fitsX =
            box.min.x >= -drone.gripperOpen / 2.0f &&
            box.max.x <= drone.gripperOpen / 2.0f;

        float clearance = 0.5;

        bool fitsZ =
            box.min.z >= -gripper_depth / 2.0f - clearance &&
            box.max.z <= gripper_depth / 2.0f + clearance;

        bool below = box.max.y <= -0.8f;

        if (fitsX && fitsZ && below) return n;
    }

    return -1;
}

// struct house
struct House
{
    Vector3 position;
    Vector3 size;
    Color color;
};

// checks if 2 boxes touch
static bool BoxesTouch(BoundingBox b1, BoundingBox b2) {

    return 
        b1.min.x < b2.max.x - 0.001f &&
        b1.max.x > b2.min.x + 0.001f &&

        b1.min.y < b2.max.y - 0.001f &&
        b1.max.y > b2.min.y + 0.001f &&

        b1.min.z < b2.max.z - 0.001f &&
        b1.max.z > b2.min.z + 0.001f;

}

// test collision
static bool HasCollision(const Drone& drone, Package packages[], House houses[]) {
    Matrix world = GetDroneFrame(drone);

    float jawX = drone.gripperOpen / 2.0f + gripper_width / 2.0f;

    std::vector<BoundingBox> boxes = {
        // upper drone
        TransformBox({0, 0.4f, 0}, {10.2f, 2.4f, 10.5f}, world),

        // grippers
        TransformBox({-jawX, -1.6f, 0}, {gripper_width, gripper_height, gripper_depth}, world),
        
        TransformBox({jawX, -1.6f, 0}, {gripper_width, gripper_height, gripper_depth}, world),

        // skids
        TransformBox({-2.5f, -1.34f, 0}, {skid_width, 1.88f, skid_depth}, world),

        TransformBox({2.5f, -1.34f, 0}, {skid_width, 1.88f, skid_depth}, world)

    };

    // add box of package if held
    if (heldPackage != -1) {

        boxes.push_back(
            TransformBox(
            {0, 0, 0},
            {1, 1, 1},
            ParentChild(world, heldLocal)
            )
        );
    }

    for (BoundingBox box : boxes) {

        // ground collision
        if (box.min.y < -10.001f) return true;

        // package collision
        for (int n = 0; n < 6; n++) {
            if (n == heldPackage) continue;

            BoundingBox packageBox = TransformBox(
                {0, 0, 0},
                {1, 1, 1},
                packages[n].world
            );

            if (BoxesTouch(box, packageBox)) return true;
        }

        // building and roof collision
        for (int n = 0; n < 8; n++) {
            BoundingBox houseBox = MakeBox(houses[n].position, houses[n].size);

            // include roof height and overhang
            houseBox.max.y += 0.2f;

            houseBox.min.x -= 0.15f;
            houseBox.max.x += 0.15f;

            houseBox.min.z -= 0.15f;
            houseBox.max.z += 0.15f;

            if (BoxesTouch(box, houseBox)) return true;
        }
    }
    
    return false;
}

// release package
static void ReleasePackage(Drone &drone, Package packages[], House houses[]) {
    if (heldPackage == -1 || dropPackage != -1) return;

    Matrix world = ParentChild(
        GetDroneFrame(drone),
        heldLocal
    );

    // build box around package
    BoundingBox box = TransformBox(
        {0, 0, 0}, {1, 1, 1}, world
    );

    for (int n = 0; n < 8; n++) {
        // roof dimensions
        BoundingBox roof = MakeBox(houses[n].position, houses[n].size);

        roof.min.x -= 0.15f; roof.max.x += 0.15f;
        roof.min.z -= 0.15f; roof.max.z += 0.15f;
        roof.max.y += 0.2f;

        // check if package is above roof
        bool aboveRoof = 
            box.min.x >= roof.min.x && box.max.x <= roof.max.x &&
            box.min.z >= roof.min.z && box.max.z <= roof.max.z &&
            box.min.y >= roof.max.y + 0.5f;

        if (aboveRoof) {
            BoundingBox house_p = box;
            house_p.min.y = roof.max.y;

            // check if another package is on the roof
            for (int p = 0; p < 6; p++) {
                if (p == heldPackage) continue;

                BoundingBox other = TransformBox({0, 0, 0}, {1, 1, 1}, packages[p].world);

                if (BoxesTouch(house_p, other)) return;
            }

            // releases package
            packages[heldPackage].world = world;

            dropTargetY = world.m13 + roof.max.y - box.min.y;

            dropPackage = heldPackage;
            heldPackage = -1;

            return;
        }
    }
}

// deliver package
static void DeliveredPackage(Package packages[], float dt) {
    if (dropPackage == -1) return;

    Package &p = packages[dropPackage];

    p.world.m13 -= dropSpeed * dt;

    if (p.world.m13 <= dropTargetY) {

        p.world.m13 = dropTargetY;
        p.delivered = true;

        dropPackage = -1;
    }
}

// grab package
static void GrabPackage(Drone& drone, Package packages[], House houses[], float dt) {
    if (curPackage == -1) return;

    Package& p = packages[curPackage];

    // store drone's previous state
    Drone previous = drone;

    float speed = 2.0f;

    drone.pitch = 0.0f;
    drone.roll = 0.0f;

    // find pickup position,  calc pickup height, calc required gripper width
    Vector3 center = {
        p.position.x,
        drone.position.y,
        p.position.z
    };

    float targetY = p.position.y + p.size.y / 2.0f + 1.6f;

    float width = 
        fabsf(cosf(drone.yaw)) * p.size.x +
        fabsf(sinf(drone.yaw)) * p.size.z;

    // move drone to package's center
    if (Vector3Distance(drone.position, center) > 0.001f) {
        drone.position = Vector3MoveTowards(drone.position, center, speed * dt);
    }

    // move drone to pickup height
    else if (fabsf(drone.position.y - targetY) > 0.001f) {
        drone.position.y += Clamp(targetY - drone.position.y, -speed * dt, speed * dt);
    }

    // close grippers
    else if (drone.gripperOpen > width + 0.001f) {
        drone.gripperOpen = fmaxf(width, drone.gripperOpen - gripper_speed * dt);
    }

    // attach package
    else {
        Matrix packageWorld = TRS(
            p.position,
            Vector3{0, 1, 0},
            0,
            p.size
        );

        // stores package transform relative to drone
        heldLocal = MatrixMultiply(
            packageWorld,
            MatrixInvert(GetDroneFrame(drone))
        );

        heldPackage = curPackage;
        curPackage = -1;
    }

    if (HasCollision(drone, packages, houses)) {
        drone = previous;
        curPackage = -1;
        heldPackage = -1;
    }
}

// controls drone movement 
static void UpdateDrone(Drone& drone, float dt) {
    float moveSpeed = 10.0f;
    float turnSpeed = 1.5f;
    float propellerSpeed = 1200.0f;

    float maxTilt = DEG2RAD * 10.0f;
    float tiltSpeed = 5.0f;

    float targetPitch = 0.0f;
    float targetRoll = 0.0f;

    Vector3 forward = { -sinf(drone.yaw), 0.0f, -cosf(drone.yaw)};
    Vector3 right = { cosf(drone.yaw), 0.0f, -sinf(drone.yaw)};
    
    // forward / backward
    if (IsKeyDown(KEY_W)) {drone.position = Vector3Add(drone.position, Vector3Scale(forward, moveSpeed * dt)); 
    targetPitch = -maxTilt;}

    if (IsKeyDown(KEY_S)) {drone.position = Vector3Add(drone.position, Vector3Scale(forward, -moveSpeed * dt));
    targetPitch = maxTilt;}

    // left / right
    if (IsKeyDown(KEY_A)) {drone.position = Vector3Add(drone.position, Vector3Scale(right, -moveSpeed * dt));
    targetRoll = maxTilt;}

    if (IsKeyDown(KEY_D)) {drone.position = Vector3Add(drone.position, Vector3Scale(right, moveSpeed * dt));
    targetRoll = -maxTilt;}

    // up / down, bonus- propeller speed changes when ascending/ descending
    if (IsKeyDown(KEY_R)) {drone.position.y += moveSpeed * dt; propellerSpeed = 1600.0f;}
    if (IsKeyDown(KEY_F)) {drone.position.y -= moveSpeed * dt; propellerSpeed = 900.0f;}

    // rotate left / right
    if (IsKeyDown(KEY_Q)) drone.yaw += turnSpeed * dt;
    if (IsKeyDown(KEY_E)) drone.yaw -= turnSpeed * dt;

    // smooth banking
    drone.pitch += (targetPitch - drone.pitch) * tiltSpeed * dt;
    drone.roll += (targetRoll - drone.roll) * tiltSpeed * dt;

    // turn propellers on
    if (IsKeyPressed(KEY_SPACE)) drone.animate = !drone.animate;

    if (drone.animate) drone.propellerDeg += propellerSpeed * dt;

    if (IsKeyDown(KEY_Z)) {
        drone.gripperOpen += gripper_speed * dt;
    }

    if (IsKeyDown(KEY_X)) {
        drone.gripperOpen -= gripper_speed * dt;
    }

    drone.gripperOpen = Clamp(
        drone.gripperOpen,
        gripper_min,
        gripper_max
    );

}

// draw rotor assembly (called 4x for rotor)
static void DrawRotorAssembly(Matrix droneFrameWorld, Model& cubeModel, Model& cylModel, Shader lighting, Vector3 armOffset, float armAngle, float d, float propellerDeg) 
{
    Color armColor = Color{135, 206, 235, 255};
    Color motorColor = Color{46, 116, 172, 255};
    Color shaftColor = Color{85, 87, 88, 255};
    Color hubColor = Color{10, 70, 119, 255};
    Color bladeColor = Color{224, 224, 224, 255};

    Matrix armFrameWorld = ParentChild(
        droneFrameWorld,
        TRS(
            armOffset,
            Vector3{0, 1, 0},
            DEG2RAD * armAngle,
            Vector3{1, 1, 1}
        )
    );

    Matrix armWorld = ParentChild(
        armFrameWorld,
        TRS(
            Vector3{0, 0, 0},
            Vector3{0, 1, 0},
            0,
            Vector3{arm_width, arm_height, arm_depth}
        )
    );

    Matrix motorFrameWorld = ParentChild(
        armFrameWorld,
        TRS(
            Vector3{arm_width / 2.0f, 0, 0},
            Vector3{0, 1, 0},
            0,
            Vector3{1, 1, 1}
        )
    );

    Matrix motorWorld = ParentChild(
        motorFrameWorld,
        TRS(
            Vector3{0, 0, 0},
            Vector3{0, 1, 0},
            0,
            Vector3{motor_radius, motor_height, motor_radius}
        )
    );

    Matrix shaftFrameWorld = ParentChild(
        motorFrameWorld,
        TRS(
            Vector3{0, motor_height / 2.0f + shaft_height / 2.0f, 0},
            Vector3{0, 1, 0},
            0,
            Vector3{1, 1, 1}
        )
    );

    Matrix shaftWorld = ParentChild(
        shaftFrameWorld,
        TRS(
            Vector3{0, 0, 0},
            Vector3{0, 1, 0},
            0,
            Vector3{shaft_radius, shaft_height, shaft_radius}
        )
    );

    Matrix hubFrameWorld = ParentChild(
        shaftFrameWorld,
        TRS(
            Vector3{0, shaft_height + hub_height / 2.0f, 0},
            Vector3{0, 1, 0},
            DEG2RAD * propellerDeg * d,
            Vector3{1, 1, 1}
        )
    );

    Matrix hubWorld = ParentChild(
        hubFrameWorld,
        TRS(
            Vector3{0, 0, 0},
            Vector3{0, 1, 0},
            0,
            Vector3{hub_radius, hub_height, hub_radius}
        )
    );

    Matrix blade1World = ParentChild(
        hubFrameWorld,
        TRS(
            Vector3{blade_length / 2.0f, 0, 0},
            Vector3{0, 1, 0},
            0,
            Vector3{blade_length, blade_height, blade_width}
        )
    );

    Matrix blade2World = ParentChild(
        hubFrameWorld,
        TRS(
            Vector3{-blade_length / 2.0f, 0, 0},
            Vector3{0, 1, 0},
            0,
            Vector3{blade_length, blade_height, blade_width}
        )
    );
    DrawModelWithWorldMatrix(cubeModel, armWorld, lighting, armColor);
    DrawModelWithWorldMatrix(cylModel, motorWorld, lighting, motorColor);
    DrawModelWithWorldMatrix(cylModel, shaftWorld, lighting, shaftColor);
    DrawModelWithWorldMatrix(cylModel, hubWorld, lighting, hubColor);
    DrawModelWithWorldMatrix(cubeModel, blade1World, lighting, bladeColor);
    DrawModelWithWorldMatrix(cubeModel, blade2World, lighting, bladeColor);
}

// draw landing gear
static void DrawLandingGear(Matrix droneFrameWorld, Model& cubeModel, Shader lighting) {
  
    Color legColor = Color{85, 94, 101, 255};
    Color skidColor = Color{85, 94, 101, 255};

    Matrix leftFrontLeg = ParentChild(
        droneFrameWorld,
        TRS(
            Vector3{-2.50f, -1.2f, -0.84f},
            Vector3{0, 1, 0},
            0,
            Vector3{leg_width, leg_height, leg_depth}
        )
    );

    Matrix leftBackLeg = ParentChild(
        droneFrameWorld,
        TRS(
            Vector3{-2.50f, -1.2f, 0.84f},
            Vector3{0, 1, 0},
            0,
            Vector3{leg_width, leg_height, leg_depth}
        )
    );

    Matrix rightFrontLeg = ParentChild(
        droneFrameWorld,
        TRS(
            Vector3{2.50f, -1.2f, -0.84f},
            Vector3{0, 1, 0},
            0,
            Vector3{leg_width, leg_height, leg_depth}
        )
    );

    Matrix rightBackLeg = ParentChild(
        droneFrameWorld,
        TRS(
            Vector3{2.50f, -1.2f, 0.84f},
            Vector3{0, 1, 0},
            0,
            Vector3{leg_width, leg_height, leg_depth}
        )
    );

    Matrix leftSkid = ParentChild (
        droneFrameWorld,
        TRS (
            Vector3{-2.50f, -2.16f, 0},
            Vector3{0, 1, 0},
            0,
            Vector3{skid_width, skid_height, skid_depth}
        )
    );

    Matrix rightSkid = ParentChild (
        droneFrameWorld,
        TRS (
            Vector3{2.50f, -2.16f, 0},
            Vector3{0, 1, 0},
            0,
            Vector3{skid_width, skid_height, skid_depth}
        )
    );

    DrawModelWithWorldMatrix(cubeModel, leftFrontLeg, lighting, legColor);
    DrawModelWithWorldMatrix(cubeModel, leftBackLeg, lighting, legColor);
    DrawModelWithWorldMatrix(cubeModel, rightFrontLeg, lighting, legColor);
    DrawModelWithWorldMatrix(cubeModel, rightBackLeg, lighting, legColor);

    DrawModelWithWorldMatrix(cubeModel, leftSkid, lighting, skidColor);
    DrawModelWithWorldMatrix(cubeModel, rightSkid, lighting, skidColor);
}

// draw grippers
static void DrawGripper(Matrix droneFrameWorld, Model& cubeModel, Shader lighting, float opening, bool showMount = true) {
    Color mountColor = {170, 175, 180, 255};
    Color gripperColor = {70, 140, 160, 255};

    Matrix mountWorld = ParentChild(
        droneFrameWorld,
        TRS (
            Vector3{0.0f, -0.65f, 0.0f},
            Vector3{0, 1, 0},
            0.0f,
            Vector3{4.24f, 0.3f, 3.4f}
        )
    );

    if (showMount) {
        DrawModelWithWorldMatrix(
            cubeModel, mountWorld, lighting, mountColor
        );
    }

    float jawX = opening / 2.0f + gripper_width / 2.0f;

    Matrix leftGripperWorld = ParentChild (
        droneFrameWorld,
        TRS (
            Vector3{-jawX, -1.6f, 0.0f},
            Vector3{0, 1, 0},
            0.0f,
            Vector3{gripper_width, gripper_height, gripper_depth}
        )
    );

    
    Matrix rightGripperWorld = ParentChild (
        droneFrameWorld,
        TRS (
            Vector3{jawX, -1.6f, 0.0f},
            Vector3{0, 1, 0},
            0.0f,
            Vector3{gripper_width, gripper_height, gripper_depth}
        )
    );

    DrawModelWithWorldMatrix(cubeModel, leftGripperWorld, lighting, gripperColor);
    DrawModelWithWorldMatrix(cubeModel, rightGripperWorld, lighting, gripperColor);

}

// draw packages
static void DrawPackages(Package packages[], Model& packageModel, Shader lighting, const Drone& drone) {
    int laserLoc = GetShaderLocation(lighting, "laser");
    
    for (int n = 0; n < 6; n++) {

        Matrix packageWorld = packages[n].world;

        if (n == heldPackage) {

            packageWorld = ParentChild(
                GetDroneFrame(drone),
                heldLocal
            );
       }

       int active = (n == scan) ? 1 : 0;

       SetShaderValue(lighting, laserLoc, &active, SHADER_UNIFORM_INT);

       DrawModelWithWorldMatrix(packageModel, packageWorld, lighting, WHITE);
    }

    int active = 0;
    SetShaderValue(lighting, laserLoc, &active, SHADER_UNIFORM_INT);
}

// calculates UV coordinates from grid row and column
static Vector2 SolutionGroundUV(int column, int row, int cells, float repeats)
{
    /*u represents x-axis (column) coordinates, v represents z-axis (row) coordinates
    divide by cells to normalize coordinates
    multiply by repeats to make tiles that repeat across texture*/
    return {repeats * (float)column / cells, 
            repeats * (float)row / cells};
}

// tarmac mesh
struct Vertex
{
    Vector3 position;
    Vector3 normal;
    Vector2 uv;
};

struct Builder
{
    std::vector<Vertex> vertices;
    std::vector<unsigned short> indices;
};

static void AppendQuad(Builder &builder, const Vertex q[4])
{
    unsigned short base = (unsigned short)builder.vertices.size();
    for (int k = 0; k < 4; ++k)
    {
        builder.vertices.push_back(q[k]);
    }

    const int triangleCorners[6] = {0, 1, 2, 0, 2, 3};
    for (int k = 0; k < 6; ++k)
    {
        builder.indices.push_back((unsigned short)(base + triangleCorners[k]));
    }
}

static Mesh FinishMesh(const Builder &builder)
{
    Mesh mesh = {};
    mesh.vertexCount = (int)builder.vertices.size();
    mesh.triangleCount = (int)builder.indices.size() / 3;
    mesh.vertices = (float *)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
    mesh.normals = (float *)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
    mesh.texcoords = (float *)MemAlloc(mesh.vertexCount * 2 * sizeof(float));
    mesh.indices = (unsigned short *)MemAlloc(builder.indices.size() * sizeof(unsigned short));

    for (int i = 0; i < mesh.vertexCount; ++i)
    {
        const Vertex &v = builder.vertices[i];
        mesh.vertices[3 * i] = v.position.x;
        mesh.vertices[3 * i + 1] = v.position.y;
        mesh.vertices[3 * i + 2] = v.position.z;
        mesh.normals[3 * i] = v.normal.x;
        mesh.normals[3 * i + 1] = v.normal.y;
        mesh.normals[3 * i + 2] = v.normal.z;

        mesh.texcoords[2 * i] = v.uv.x;
        mesh.texcoords[2 * i + 1] = v.uv.y;
    }
    for (int i = 0; i < (int)builder.indices.size(); ++i)
    {
        mesh.indices[i] = builder.indices[i];
    }

    UploadMesh(&mesh, false);
    return mesh;
}

// build tarmac
static Mesh BuildTarmac(float repeats)
{
    Builder builder;
    const int cells = 12;
    const float length = 32.0f, width = 32.0f;

    for (int row = 0; row < cells; ++row)
    {
        for (int col = 0; col < cells; ++col)
        {
            // Start at front left, advance +X along rows and -Z between rows.
            // +X cross -Z is +Y, giving upward-facing triangles.
            const int dc[4] = {0, 1, 1, 0}, dr[4] = {0, 0, 1, 1};

            Vertex q[4];

            for (int k = 0; k < 4; ++k)
            {
                int c = col + dc[k], r = row + dr[k];
                q[k].position = {
                    -length / 2 + length * c / cells, 
                    0.0f,
                    width / 2 - width * r / cells
                };
                q[k].normal = {0, 1, 0};
                q[k].uv = SolutionGroundUV(c, r, cells, repeats);
            }
            AppendQuad(builder, q);
        }
    }
    return FinishMesh(builder);
}

// map each face and vertex corner to UV coordinates
static Vector2 SolutionCubeUV(int face, int corner, float repeats)
{
    static const Vector2 corners[6][4] = {
        {{1, 1}, {1, 0}, {0, 0}, {0, 1}}, // back
        {{1, 0}, {0, 0}, {0, 1}, {1, 1}}, // top: face 2
        {{0, 1}, {1, 1}, {1, 0}, {0, 0}}, // left
        {{1, 1}, {1, 0}, {0, 0}, {0, 1}}, // right
        {{0, 1}, {1, 1}, {1, 0}, {0, 0}}, // front
        {{0, 1}, {1, 1}, {1, 0}, {0, 0}}  // bottom: face 6
    };
    return Vector2Scale(corners[face][corner], repeats);
}


static Mesh BuildCube(int onlyFace)
{
    const Vector3 positions[8] = {
        {-0.5, -0.5, -0.5}, {0.5, -0.5, -0.5}, 
        {0.5, 0.5, -0.5}, {-0.5, 0.5, -0.5},
        {-0.5, -0.5, 0.5},  {0.5, -0.5, 0.5},  
        {0.5, 0.5, 0.5},  {-0.5, 0.5, 0.5}
    };

    const int faces[6][4] = {
        {0, 3, 2, 1}, {2, 3, 7, 6}, 
        {0, 4, 7, 3}, {1, 2, 6, 5}, 
        {4, 5, 6, 7}, {0, 1, 5, 4}
    };

    const Vector3 normals[6] = {
        {0, 0, -1}, {0, 1, 0}, 
        {-1, 0, 0}, {1, 0, 0},  
        {0, 0, 1}, {0, -1, 0}
    };

    Builder builder;

    for (int face = 0; face < 6; ++face)
    {
        if (onlyFace >= 0 && face != onlyFace)
            continue;

        Vertex q[4];

        for (int k = 0; k < 4; ++k)
        {
            q[k].position = positions[faces[face][k]];
            q[k].normal = normals[face];
            q[k].uv = SolutionCubeUV(face, k, 1.0f);
        }
        AppendQuad(builder, q);
    }
    return FinishMesh(builder);
}

static Model BuildPackageModel(Texture2D box_side, Texture2D box_top, Shader shader)
{
    Model cube = {};

    cube.transform = MatrixIdentity();

    cube.meshCount = 6;
    cube.materialCount = 2;

    cube.meshes = (Mesh *)MemAlloc(6 * sizeof(Mesh));
    cube.materials = (Material *)MemAlloc(2 * sizeof(Material));
    cube.meshMaterial = (int *)MemAlloc(6 * sizeof(int));

    for (int m = 0; m < 2; ++m)
    {
        cube.materials[m] = LoadMaterialDefault();
        cube.materials[m].shader = shader;
    }
    SetMaterialTexture(&cube.materials[0], MATERIAL_MAP_DIFFUSE, box_side);
    SetMaterialTexture(&cube.materials[1], MATERIAL_MAP_DIFFUSE, box_top);

    for (int face = 0; face < 6; ++face) {
        cube.meshes[face] = BuildCube(face);
        cube.meshMaterial[face] = (face == 1) ? 1 : 0;
    }
    return cube;
}

static Model BuildDroneBodyModel(Texture2D plain, Texture2D top, Texture2D front, Shader shader) {
    Model body = {};

    body.transform = MatrixIdentity();

    body.meshCount = 6;
    body.materialCount = 3;

    body.meshes = (Mesh *)MemAlloc(6 * sizeof(Mesh));
    body.materials = (Material *)MemAlloc(3 * sizeof(Material));
    body.meshMaterial = (int *)MemAlloc(6 * sizeof(int));

    for (int m = 0; m < 3; ++m)
    {
        body.materials[m] = LoadMaterialDefault();
        body.materials[m].shader = shader;
    }
    SetMaterialTexture(&body.materials[0], MATERIAL_MAP_DIFFUSE, plain);
    SetMaterialTexture(&body.materials[1], MATERIAL_MAP_DIFFUSE, top);
    SetMaterialTexture(&body.materials[2], MATERIAL_MAP_DIFFUSE, front);

    for (int face = 0; face < 6; ++face) {
        body.meshes[face] = BuildCube(face);
        if (face == 1)
            body.meshMaterial[face] = 1;
        else if (face == 4)
            body.meshMaterial[face] = 2;
        else
            body.meshMaterial[face] = 0;
    }
    return body;
}

// draw houses
static void DrawHouse(House house, Model& cubeModel, Shader lighting)
{
    Vector3 p = house.position;
    Vector3 s = house.size;

    // Main building
    Matrix houseWorld = TRS(
        p,
        Vector3{0, 1, 0},
        0.0f,
        s
    );

    DrawModelWithWorldMatrix(
        cubeModel, houseWorld, lighting, house.color
    );

    // Flat dark roof
    Matrix roofWorld = TRS(
        Vector3{
            p.x,
            p.y + s.y / 2.0f + 0.1f,
            p.z
        },
        Vector3{0, 1, 0},
        0.0f,
        Vector3{s.x + 0.3f, 0.2f, s.z + 0.3f}
    );

    DrawModelWithWorldMatrix(
        cubeModel, roofWorld, lighting,
        Color{65, 65, 65, 255}
    );

    // Door facing the tarmac (-X)
    Matrix doorWorld = TRS(
        Vector3{
            p.x - s.x / 2.0f - 0.05f,
            -9.0f,
            p.z
        },
        Vector3{0, 1, 0},
        0.0f,
        Vector3{0.1f, 2.0f, 1.2f}
    );

    DrawModelWithWorldMatrix(
        cubeModel, doorWorld, lighting,
        Color{85, 65, 45, 255}
    );
}

// draw scene
static void DrawScene(
    const Drone& drone,
    Package packages[],
    House houses[],
    Model& cubeModel,
    Model& cylModel,
    Model& tarmacModel,
    Model& grassModel,
    Model& packageModel,
    Model& droneBodyModel,
    Shader lighting,
    bool pickupView
) {

    // drone frame, body, and front-marker
    Matrix droneFrameWorld = GetDroneFrame(drone);

    Matrix droneBodyWorld = ParentChild(
        droneFrameWorld,
        TRS(
            Vector3{0, 0, 0},
            Vector3{0, 1, 0},
            0,
            Vector3{body_width, body_height, body_depth}
        )
    );

    Matrix frontMarkerWorld = ParentChild(
        droneFrameWorld,
        TRS(
            Vector3{0, 0, -body_depth / 2.0f - 0.15f},
            Vector3{0, 1, 0},
            0,
            Vector3{0.3f, 0.3f, 0.2}
        )
    );

    // ground world
    Matrix groundWorld = MatrixTranslate(0.0f, -10.0f, 0.0f);

    // field world
    Matrix fieldWorld = TRS(
        Vector3{24.0f, -10.1f, 0.0f},
        Vector3{0, 1, 0},
        0.0f,
        Vector3{12.0f, 1.0f, 12.0f}
    );

    DrawModelWithWorldMatrix(
        grassModel, fieldWorld, lighting, WHITE
    );

    Matrix neighbourhoodWorld = MatrixTranslate(
        48.0f, -10.0f, 0.0f
    );

    DrawModelWithWorldMatrix(
        grassModel, neighbourhoodWorld, lighting, WHITE
    );

    for (int i = 0; i < 8; i++)
    {
        DrawHouse(houses[i], cubeModel, lighting);
    }

    if (!pickupView) {
        DrawModelWithWorldMatrix(droneBodyModel, droneBodyWorld, lighting, WHITE);
        DrawModelWithWorldMatrix(cubeModel, frontMarkerWorld, lighting, Color{213, 30, 30, 255});

        DrawLandingGear(droneFrameWorld, cubeModel, lighting);

        DrawRotorAssembly(droneFrameWorld, cubeModel, cylModel, lighting, Vector3{body_width * 0.25f, 0, -(body_depth / 2 + arm_height / 2)}, armDeg, 1.0f, drone.propellerDeg);
        DrawRotorAssembly(droneFrameWorld, cubeModel, cylModel, lighting, Vector3{body_width * 0.25f, 0, body_depth / 2 + arm_height / 2}, -armDeg, -1.0f, drone.propellerDeg);
        DrawRotorAssembly(droneFrameWorld, cubeModel, cylModel, lighting, Vector3{-(body_width * 0.25f), 0, -(body_depth / 2 + arm_height / 2)}, armDeg2, -1.0f, drone.propellerDeg);
        DrawRotorAssembly(droneFrameWorld, cubeModel, cylModel, lighting, Vector3{-(body_width * 0.25f), 0, body_depth / 2 + arm_height / 2}, -armDeg2, 1.0f, drone.propellerDeg);
    }

    DrawGripper(droneFrameWorld, cubeModel, lighting, drone.gripperOpen, !pickupView);
    
    DrawModelWithWorldMatrix(tarmacModel, groundWorld, lighting, WHITE);
    DrawPackages(packages, packageModel, lighting, drone);

}

// pickup camera
static Camera3D PickupCamera(const Drone& drone) {
    Camera3D camera = {0};
    Matrix world = GetDroneFrame(drone);

    camera.position = Vector3Transform(Vector3{0, -0.6f, 0}, world);
    camera.target = Vector3Transform(Vector3{0, -1.6, 0}, world);
    camera.up = Vector3Normalize(
        Vector3Subtract(
            Vector3Transform(Vector3{0, -0.6f, -1}, world),
            camera.position
        )
    );

    camera.fovy = 7.0f;
    camera.projection = CAMERA_ORTHOGRAPHIC;

    return camera;
}

int main()
{
    Drone drone;
    const int W = 1600;
    const int H = 900;

    const int sidebarWidth = 350;

    const int sceneWidth = W - sidebarWidth;

    SetConfigFlags(FLAG_MSAA_4X_HINT);
    InitWindow(W, H, "Hierarchical Drone");

    RenderTexture2D mainView = LoadRenderTexture(sceneWidth, H);
    RenderTexture2D pickupView = LoadRenderTexture(320, 260);

    Camera3D cam = { 0 };
    cam.position = Vector3{ -25.0f, 4.0f, -21.0f };
    cam.target = Vector3{ 20.0f, -5.0f, 3.0f };
    cam.up = Vector3{ 0.0f, 1.0f, 0.0f };
    cam.fovy = 45.0f;
    cam.projection = CAMERA_PERSPECTIVE;

    SetTargetFPS(60);

    // ---- models ----
    Model cubeModel  = LoadModelFromMesh(GenMeshCube(1.0f, 1.0f, 1.0f));
    Model cylModel   = LoadModelFromMesh(GenMeshCylinder(1.0f, 1.0f, 24));
    Model tarmacModel = LoadModelFromMesh(BuildTarmac(8.0f));

    // ---- tarmac ----
    Texture2D tarmacTexture = LoadTexture("asphalt.png");

    SetTextureFilter(tarmacTexture, TEXTURE_FILTER_BILINEAR);
    SetTextureWrap(tarmacTexture, TEXTURE_WRAP_REPEAT);

    tarmacModel.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture = tarmacTexture;

    // ---- cardboard boxes ----
    Texture2D box_side = LoadTexture("box_side.png");
    Texture2D box_top = LoadTexture("box_top.png");

    
    SetTextureFilter(box_side, TEXTURE_FILTER_BILINEAR);
    SetTextureWrap(box_side, TEXTURE_WRAP_CLAMP);

    SetTextureFilter(box_top, TEXTURE_FILTER_BILINEAR);
    SetTextureWrap(box_top, TEXTURE_WRAP_CLAMP);

    // ---- drone ----
    Texture2D drone_front = LoadTexture("drone_front.png");
    Texture2D drone_top = LoadTexture("drone_top.png");
    Texture2D drone_plain = LoadTexture("drone_plain.png");

    SetTextureFilter(drone_front, TEXTURE_FILTER_BILINEAR);
    SetTextureFilter(drone_top, TEXTURE_FILTER_BILINEAR);
    SetTextureFilter(drone_plain, TEXTURE_FILTER_BILINEAR);

    SetTextureWrap(drone_front, TEXTURE_WRAP_CLAMP);
    SetTextureWrap(drone_top, TEXTURE_WRAP_CLAMP);
    SetTextureWrap(drone_plain, TEXTURE_WRAP_CLAMP);
    
    // ---- shader ----
    Shader lighting = LoadShaderFromMemory(lightingVs, lightingFs);

    cubeModel.materials[0].shader = lighting;
    cylModel.materials[0].shader = lighting;

    tarmacModel.materials[0].shader = lighting;

    // ---- drone ----
    Model droneBodyModel = BuildDroneBodyModel(
        drone_plain, drone_top, drone_front, lighting
    );

    // ---- package ----
    Model packageModel = BuildPackageModel(
        box_side, box_top, lighting
    );

    Package packages[6] = {
        {{0, 0, -7}, {3.0f, 2.0f, 2.5f}},
        {{7, 0, -7}, {2.5f, 1.5f, 2.0f}},
        {{0, 0,  0}, {3.5f, 1.0f, 2.5f}},
        {{7, 0,  0}, {2.0f, 2.5f, 2.0f}}, 
        {{0, 0,  7}, {2.5f, 2.0f, 3.0f}},
        {{7, 0,  7}, {3.0f, 1.5f, 3.0f}}
    };

    for (int n = 0; n < 6; ++n) {
        packages[n].position.y =
            -10.0f + packages[n].size.y / 2.0f;

        packages[n].world = TRS(
                packages[n].position,
                {0, 1, 0},
                0.0f,
                packages[n].size
        );
    }

    // ---- grass ----
    Texture2D grassTexture = LoadTexture("grass.png");

    SetTextureFilter(grassTexture, TEXTURE_FILTER_BILINEAR);
    SetTextureWrap(grassTexture, TEXTURE_WRAP_REPEAT);

    Model grassModel = LoadModelFromMesh(BuildTarmac(8.0f));

    grassModel.materials[0].shader = lighting;

    SetMaterialTexture(
        &grassModel.materials[0],
        MATERIAL_MAP_DIFFUSE,
        grassTexture
    );

    // ---- lighting uniforms ----
    Vector3 lightPos = { -30.0f, 40.0f, -25.0f };

    float ambientStrength = 0.45f;
    float specularStrength = 0.25f;
    float shininess = 65.0f;

    int lightPosLoc = GetShaderLocation(lighting, "lightPos");
    int viewPosLoc = GetShaderLocation(lighting, "viewPos");
    int ambientLoc = GetShaderLocation(lighting, "ambientStrength");
    int specularLoc = GetShaderLocation(lighting, "specularStrength");
    int shininessLoc = GetShaderLocation(lighting, "shininess");

    // ---- laser scan ----
    int currentScan = GetShaderLocation(lighting, "scan");
    int packageMin = GetShaderLocation(lighting, "packageMin");
    int packageMax = GetShaderLocation(lighting, "packageMax");
    int scanAxis = GetShaderLocation(lighting, "scanAxis");

    House houses[8] = {
        {{28, 0, -12}, {6, 4, 6}, Color{175, 195, 205, 255}},
        {{28, 0,  -4}, {6, 4, 6}, Color{200, 180, 155, 255}},
        {{28, 0,   4}, {6, 4, 6}, Color{215, 200, 180, 255}},
        {{28, 0,  12}, {6, 4, 6}, Color{175, 195, 205, 255}},

        {{37, 0, -12}, {6, 4, 6}, Color{200, 180, 155, 255}},
        {{37, 0,  -4}, {6, 4, 6}, Color{175, 195, 205, 255}},
        {{37, 0,   4}, {6, 4, 6}, Color{215, 200, 180, 255}},
        {{37, 0,  12}, {6, 4, 6}, Color{200, 180, 155, 255}}
    };

    // main loop
    for (int n = 0; n < 8; n++)
    {
        houses[n].position.y =
            -10.1f + houses[n].size.y / 2.0f;
    }

    while (!WindowShouldClose())
    {
        float dt = GetFrameTime();

        // reset drone
        if (IsKeyPressed(KEY_F1)) {
            curPackage = -1;
            heldPackage = -1;
            dropPackage = -1;
            scan = -1;

            for (int n = 0; n < 6; n++) {
                packages[n].delivered = false;

                packages[n].world = TRS(
                    packages[n].position,
                    {0, 1, 0},
                    0.0f,
                    packages[n].size
                );
            }

            drone = Drone{};
        }

        else {
            // detect package
            int detected = DetectPackage(drone, packages);

            if (IsKeyPressed(KEY_G) && detected != -1 && curPackage == -1) {
                curPackage = detected;
            }

            // grab package
            if (curPackage != -1) {
                GrabPackage(drone, packages, houses, dt);

                if (drone.animate)
                    drone.propellerDeg += 1200.0f * dt;
            } else {
                Drone previous = drone;

                // update drone
                UpdateDrone(drone, dt);

                if (heldPackage != -1)
                    drone.gripperOpen = previous.gripperOpen;

                    // test collision
                    if (HasCollision(drone, packages, houses)) {
                        drone.pitch = previous.pitch;
                        drone.roll = previous.roll;

                        if (HasCollision(drone, packages, houses)) {
                            drone.position = previous.position;
                            drone.yaw = previous.yaw;
                            drone.gripperOpen = previous.gripperOpen;
                        }
                    }
            }
        }

        // release package
        if (IsKeyPressed(KEY_V)) {
            ReleasePackage(drone, packages, houses);
        }

        DeliveredPackage(packages, dt);

        // detect package
        int detectedPackage = (curPackage != -1)
            ? curPackage: DetectPackage(drone, packages);

        // scan package
        if (scan != detectedPackage || curPackage != -1 || heldPackage != -1) scan = -1;

        // start scan
        if (IsKeyPressed(KEY_L) &&
            detectedPackage != -1 &&
            scan == -1 &&
            curPackage == -1 &&
            heldPackage == -1) {

            scan = detectedPackage;
            curScan = 0.0f;
        }

        else if (scan != -1) {
            curScan += dt / 2.5f;

            if (curScan >= 1.0f) scan = -1;
        }

        if (scan != -1) {
            BoundingBox box = TransformBox({0, 0, 0}, {1, 1, 1}, packages[scan].world);

            Matrix frame = GetDroneFrame(drone);
            Vector2 axis = Vector2Normalize(Vector2{frame.m0, frame.m2});

            SetShaderValue(lighting, currentScan, &curScan, SHADER_UNIFORM_FLOAT);
            SetShaderValue(lighting, packageMin, &box.min, SHADER_UNIFORM_VEC3);
            SetShaderValue(lighting, packageMax, &box.max, SHADER_UNIFORM_VEC3);
            SetShaderValue(lighting, scanAxis, &axis, SHADER_UNIFORM_VEC2);
        }

        // -------- set shader uniforms --------
        SetShaderValue(lighting, lightPosLoc, &lightPos, SHADER_UNIFORM_VEC3);
        SetShaderValue(lighting, viewPosLoc, &cam.position, SHADER_UNIFORM_VEC3);
        SetShaderValue(lighting, ambientLoc, &ambientStrength, SHADER_UNIFORM_FLOAT);
        SetShaderValue(lighting, specularLoc, &specularStrength, SHADER_UNIFORM_FLOAT);
        SetShaderValue(lighting, shininessLoc, &shininess, SHADER_UNIFORM_FLOAT);

        // -------- pickup camera --------

        Camera3D pickupCam = PickupCamera(drone);

        BeginTextureMode(pickupView);

        ClearBackground(Color{ 130, 190, 230, 255 });

        SetShaderValue(
            lighting, viewPosLoc, &pickupCam.position, SHADER_UNIFORM_VEC3
        );

        BeginMode3D(pickupCam);

        DrawScene(
            drone, packages, houses,
            cubeModel, cylModel, tarmacModel, grassModel, packageModel, droneBodyModel,
            lighting, true);

        if (detectedPackage != -1) {
            Package& p = packages[detectedPackage];

            DrawBoundingBox(MakeBox(p.position, p.size), RED);
        } 

        else if (heldPackage != -1) {
            Matrix packageWorld = ParentChild(
                GetDroneFrame(drone),
                heldLocal
            );

            // green outline around package
            BoundingBox box = TransformBox(
                {0, 0, 0},
                {1, 1, 1},
                packageWorld
            );
            DrawBoundingBox(box, GREEN);

        }

        EndMode3D();

        EndTextureMode();

        // -------- main camera --------
        BeginTextureMode(mainView);
        
        ClearBackground(Color{ 130, 190, 230, 255 });

        SetShaderValue(
            lighting, viewPosLoc, &cam.position, SHADER_UNIFORM_VEC3
        );

        BeginMode3D(cam);

        DrawScene(
            drone, packages, houses,
            cubeModel, cylModel, tarmacModel, grassModel, packageModel, droneBodyModel,
            lighting, false);

        EndMode3D();

        EndTextureMode();

        // -------- display both views --------

        BeginDrawing();

        ClearBackground(BLACK);

        DrawTextureRec(
            mainView.texture,
            Rectangle{
                0, 0,
                (float)mainView.texture.width,
                -(float)mainView.texture.height
            },
            Vector2{0, 0},
            WHITE
        );

        DrawRectangle(
            sceneWidth, 0,
            sidebarWidth, H,
            Color{34, 43, 54, 255}
        );

        int panelX = sceneWidth + 15;

        DrawText(
            "CPS511 | DRONE CONTROL",
            panelX, 20, 20, RAYWHITE
        );

        DrawText(
            "ORTHOGRAPHIC PICKUP CAMERA",
            panelX, 65, 16, RAYWHITE
        );

        DrawTextureRec(
            pickupView.texture,
            Rectangle{
                0, 0,
                (float)pickupView.texture.width,
                -(float)pickupView.texture.height
            },
            Vector2{(float)panelX, 95},
            WHITE
        );

        // border around camera
        DrawRectangleLines(
            panelX, 95, pickupView.texture.width, pickupView.texture.height, RAYWHITE);

        // sidebar
        DrawText("FLIGHT CONTROLS", panelX, 385, 20, RAYWHITE);
        DrawText("W/S: Forward / Backward", panelX, 425, 17, RAYWHITE);
        DrawText("A/D: Left / Right", panelX, 455, 17, RAYWHITE);

        DrawText("R/F: Up / Down", panelX, 485, 17, RAYWHITE);
        DrawText("Q/E: Rotate", panelX, 515, 17, RAYWHITE);

        DrawText("Z/X: Open / Close Gripper", panelX, 545, 17, RAYWHITE);
        DrawText("F1 : RESET", panelX, 575, 17, RAYWHITE);

        DrawText("G: Auto-grab", panelX, 605, 17, RAYWHITE);
        DrawText("V: Roof drop", panelX, 635, 17, RAYWHITE);

        DrawText("SPACE: Propellers", panelX, 665, 17, RAYWHITE);
        DrawText("L: Laser scan", panelX, 695, 17, RAYWHITE);

        EndDrawing();
        
    }

    UnloadShader(lighting);
    UnloadModel(cubeModel);
    UnloadModel(cylModel);
    UnloadModel(tarmacModel);
    UnloadModel(packageModel);
    UnloadModel(droneBodyModel);
    UnloadModel(grassModel);

    CloseWindow();
    return 0;
}