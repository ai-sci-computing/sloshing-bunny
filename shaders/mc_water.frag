#version 410 core

in vec3 vWorldPos;
in vec3 vViewPos;
in vec3 vNormal;

uniform sampler2D sceneTex;
uniform sampler2D containerDepthTex;
uniform samplerCube envMap;
uniform int hasContainerDepth;
uniform int hasEnvMap;
uniform mat4 invView;
uniform vec2 viewport;

uniform vec3 waterColor;
uniform float waterAbsorption;
uniform vec3 lightDirection;

out vec4 FragColor;

void main() {
    vec3 normal = normalize(vNormal);
    vec3 viewDir = normalize(-vViewPos);

    // Flip normal if back-facing
    if (dot(normal, viewDir) < 0.0) normal = -normal;

    vec2 screenUV = gl_FragCoord.xy / viewport;

    // Clip fluid outside container silhouette
    if (hasContainerDepth != 0) {
        float containerNDC = texture(containerDepthTex, screenUV).r;
        if (containerNDC >= 0.9999) discard;
    }

    // Lighting
    vec3 lightDir = normalize(lightDirection);

    // Fresnel (Schlick, water n=1.33)
    float cosTheta = max(dot(normal, viewDir), 0.0);
    float fresnel = 0.02 + 0.98 * pow(1.0 - cosTheta, 5.0);

    // Reflection via environment cubemap — subdued for water (not chrome)
    vec3 reflectDir = reflect(-viewDir, normal);
    vec3 worldReflect = mat3(invView) * reflectDir;
    vec3 reflectColor;
    if (hasEnvMap != 0) {
        reflectColor = texture(envMap, worldReflect).rgb;
    } else {
        reflectColor = vec3(0.3, 0.45, 0.6);
    }

    // Refraction: distort background through the water surface
    vec2 refractOffset = normal.xy * 0.04;
    vec3 background = texture(sceneTex, screenUV + refractOffset).rgb;

    // Approximate thickness from viewing angle: edges are thicker
    float edgeFactor = 1.0 - cosTheta;
    float thickness = edgeFactor * edgeFactor * 1.5;

    // Water body color via Beer's law absorption
    float thickFactor = clamp(thickness * waterAbsorption, 0.0, 1.0);
    vec3 tintedBg = background * mix(vec3(1.0), waterColor, 0.2 + 0.4 * thickFactor);
    vec3 refracted = mix(tintedBg, waterColor * 0.7, 0.05 + 0.2 * thickFactor);

    // Diffuse — subtle, mostly ambient
    float diffuse = max(dot(normal, lightDir), 0.0) * 0.2 + 0.8;

    // Specular (Blinn-Phong) — soft, water-like
    vec3 halfVec = normalize(lightDir + viewDir);
    float spec = pow(max(dot(normal, halfVec), 0.0), 80.0);
    // Subtle secondary highlight
    vec3 lightDir2 = normalize(vec3(-0.3, 0.8, -0.5));
    vec3 halfVec2 = normalize(lightDir2 + viewDir);
    float spec2 = pow(max(dot(normal, halfVec2), 0.0), 40.0);

    // Combine: refraction-dominant, reflection only at glancing angles
    vec3 color = mix(refracted * diffuse, reflectColor, fresnel * 0.8);
    color += vec3(1.0) * spec * 0.5;
    color += vec3(0.8, 0.9, 1.0) * spec2 * 0.12;

    FragColor = vec4(color, 1.0);
}
