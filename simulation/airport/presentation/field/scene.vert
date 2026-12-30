in vec3 position;
in vec3 normal;
in vec3 albedo;
in float material;
uniform mat4 model;
uniform mat4 viewProjection;
out vec3 w;
out vec3 n;
out vec3 color;
flat out int kind;
void main() {
    vec4 world = model * vec4(position, 1.);
    w = world.xyz;
    n = mat3(model) * normal;
    color = albedo;
    kind = int(material + .5);
    gl_Position = viewProjection * world;
}
