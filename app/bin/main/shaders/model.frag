#version 330 core

in vec3 fragNormal;
in vec3 fragPos;

uniform int isSelected;
uniform int isColliding;
uniform vec3 cameraPos;
uniform vec3 baseColor;

out vec4 outColor;

vec3 shade(vec3 color, vec3 norm, vec3 viewDir) {
    vec3 lightDir = normalize(vec3(0.5, 1.0, 0.4));
    vec3 ambient = mix(vec3(0.20, 0.20, 0.22), vec3(0.34, 0.36, 0.40), norm.y * 0.5 + 0.5);
    float key = max(dot(norm, lightDir), 0.0) * 0.50;
    float headlight = max(dot(norm, viewDir), 0.0) * 0.25;
    float specular = pow(max(dot(norm, normalize(lightDir + viewDir)), 0.0), 40.0) * 0.12;
    return color * (ambient + key + headlight) + specular;
}

void main() {
    vec3 norm = normalize(fragNormal);
    vec3 viewDir = normalize(cameraPos - fragPos);
    float facing = max(dot(viewDir, norm), 0.0);

    vec3 finalColor;
    if (isColliding == 1) {
        float rim = pow(1.0 - facing, 2.0);
        finalColor = mix(shade(vec3(0.95, 0.24, 0.22), norm, viewDir), vec3(1.0, 0.6, 0.3), rim * 0.9);
    } else if (isSelected == 1) {
        float rim = pow(1.0 - facing, 2.2);
        finalColor = mix(shade(vec3(0.88, 0.82, 0.72), norm, viewDir), vec3(0.15, 0.85, 1.0), rim * 0.85);
    } else {
        finalColor = shade(baseColor, norm, viewDir);
    }
    outColor = vec4(finalColor, 1.0);
}
