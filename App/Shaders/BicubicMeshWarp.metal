#include <metal_stdlib>
using namespace metal;

struct HCVertexOut {
    float4 position [[position]];
    float2 srcUV;
};

struct HCWarpUniforms {
    float4 texSizes;     // (inLumaW, inLumaH, inChromaW, inChromaH)
    float4 sharpAndEdge; // (casStrength, edgeMode [0=black,1=mirror], isFullRange601, isFrontCamera)
    float4 horizonHud;   // (rollAngleRad, showLevelHud, isLocked360, aspectOut)
};

vertex HCVertexOut vertex_warp_mesh(
    const device float4* vertices [[buffer(0)]],
    uint vid [[vertex_id]]
) {
    const float4 v = vertices[vid];
    HCVertexOut out;
    out.position = float4(v.x, v.y, 0.0f, 1.0f);
    out.srcUV = v.zw;
    return out;
}

// Rotates native .landscapeRight NDC by 90 deg CW for Portrait-locked MTKView (+ optional selfie mirror)
vertex HCVertexOut vertex_warp_preview(
    const device float4* vertices [[buffer(0)]],
    constant HCWarpUniforms& u [[buffer(1)]],
    uint vid [[vertex_id]]
) {
    const float4 v = vertices[vid];
    HCVertexOut out;
    const float px = (u.sharpAndEdge.w > 0.5f) ? -v.y : v.y;
    const float py = -v.x;
    out.position = float4(px, py, 0.0f, 1.0f);
    out.srcUV = v.zw;
    return out;
}

inline float2 mirrorUV(float2 uv) {
    float2 m = fmod(abs(uv), 2.0f);
    if (m.x > 1.0f) m.x = 2.0f - m.x;
    if (m.y > 1.0f) m.y = 2.0f - m.y;
    return clamp(m, 0.0f, 1.0f);
}

// Evaluates 16-texel 2D Cubic B-Spline using 4 hardware bilinear samples on PowerVR TMU
inline float sampleBSpline4TapLuma(
    texture2d<float, access::sample> tex,
    sampler linSamp,
    float2 uv,
    float2 texSize
) {
    const float2 invSize = 1.0f / max(texSize, float2(1.0f));
    const float2 tc = uv * texSize - 0.5f;
    const float2 f = fract(tc);
    const float2 i = tc - f;

    const float2 f2 = f * f;
    const float2 f3 = f2 * f;

    const float2 w0 = (1.0f / 6.0f) * (-f3 + 3.0f * f2 - 3.0f * f + 1.0f);
    const float2 w1 = (1.0f / 6.0f) * (3.0f * f3 - 6.0f * f2 + 4.0f);
    const float2 w2 = (1.0f / 6.0f) * (-3.0f * f3 + 3.0f * f2 + 3.0f * f + 1.0f);
    const float2 w3 = (1.0f / 6.0f) * f3;

    const float2 g0 = w0 + w1;
    const float2 g1 = w2 + w3;
    const float2 h0 = (w1 / max(g0, float2(1e-5f))) - 0.5f + i;
    const float2 h1 = (w3 / max(g1, float2(1e-5f))) + 1.5f + i;

    const float2 uv00 = h0 * invSize;
    const float2 uv10 = float2(h1.x, h0.y) * invSize;
    const float2 uv01 = float2(h0.x, h1.y) * invSize;
    const float2 uv11 = h1 * invSize;

    const float s00 = tex.sample(linSamp, uv00).r;
    const float s10 = tex.sample(linSamp, uv10).r;
    const float s01 = tex.sample(linSamp, uv01).r;
    const float s11 = tex.sample(linSamp, uv11).r;

    const float top = mix(s10, s00, g0.x);
    const float bot = mix(s11, s01, g0.x);
    return mix(bot, top, g0.y);
}

inline float2 sampleBSpline4TapChroma(
    texture2d<float, access::sample> tex,
    sampler linSamp,
    float2 uv,
    float2 texSize
) {
    const float2 invSize = 1.0f / max(texSize, float2(1.0f));
    const float2 tc = uv * texSize - 0.5f;
    const float2 f = fract(tc);
    const float2 i = tc - f;

    const float2 f2 = f * f;
    const float2 f3 = f2 * f;

    const float2 w0 = (1.0f / 6.0f) * (-f3 + 3.0f * f2 - 3.0f * f + 1.0f);
    const float2 w1 = (1.0f / 6.0f) * (3.0f * f3 - 6.0f * f2 + 4.0f);
    const float2 w2 = (1.0f / 6.0f) * (-3.0f * f3 + 3.0f * f2 + 3.0f * f + 1.0f);
    const float2 w3 = (1.0f / 6.0f) * f3;

    const float2 g0 = w0 + w1;
    const float2 g1 = w2 + w3;
    const float2 h0 = (w1 / max(g0, float2(1e-5f))) - 0.5f + i;
    const float2 h1 = (w3 / max(g1, float2(1e-5f))) + 1.5f + i;

    const float2 s00 = tex.sample(linSamp, h0 * invSize).rg;
    const float2 s10 = tex.sample(linSamp, float2(h1.x, h0.y) * invSize).rg;
    const float2 s01 = tex.sample(linSamp, float2(h0.x, h1.y) * invSize).rg;
    const float2 s11 = tex.sample(linSamp, h1 * invSize).rg;

    const float2 top = mix(s10, s00, g0.x);
    const float2 bot = mix(s11, s01, g0.x);
    return mix(bot, top, g0.y);
}

fragment float4 fragment_bicubic5tap_luma(
    HCVertexOut in [[stage_in]],
    texture2d<float, access::sample> lumaTex [[texture(0)]],
    sampler linSamp [[sampler(0)]],
    constant HCWarpUniforms& u [[buffer(0)]]
) {
    float2 uv = in.srcUV;
    const bool inBounds = (uv.x >= 0.0f && uv.x <= 1.0f && uv.y >= 0.0f && uv.y <= 1.0f);
    if (!inBounds) {
        if (u.sharpAndEdge.y < 0.5f) {
            return float4(0.0f, 0.0f, 0.0f, 1.0f);
        }
        uv = mirrorUV(uv);
    }

    const float2 texSize = u.texSizes.xy;
    const float cBSpline = sampleBSpline4TapLuma(lumaTex, linSamp, uv, texSize);
    const float cLin = lumaTex.sample(linSamp, uv).r;

    // 5-Tap Deconvolved Contrast-Adaptive Sharpening (CAS) with anti-ringing guard
    const float cas = clamp(u.sharpAndEdge.x, 0.0f, 1.2f);
    const float detail = cLin - cBSpline;
    const float haloGuard = clamp(1.0f - abs(cLin - 0.5f) * 1.4f, 0.25f, 1.0f);
    const float outY = clamp(cBSpline + (0.65f + cas * haloGuard) * detail, 0.0f, 1.0f);
    return float4(outY, 0.0f, 0.0f, 1.0f);
}

fragment float4 fragment_bicubic4tap_chroma(
    HCVertexOut in [[stage_in]],
    texture2d<float, access::sample> chromaTex [[texture(0)]],
    sampler linSamp [[sampler(0)]],
    constant HCWarpUniforms& u [[buffer(0)]]
) {
    float2 uv = in.srcUV;
    const bool inBounds = (uv.x >= 0.0f && uv.x <= 1.0f && uv.y >= 0.0f && uv.y <= 1.0f);
    if (!inBounds) {
        if (u.sharpAndEdge.y < 0.5f) {
            return float4(0.5f, 0.5f, 0.0f, 1.0f);
        }
        uv = mirrorUV(uv);
    }

    const float2 uvVal = sampleBSpline4TapChroma(chromaTex, linSamp, uv, u.texSizes.zw);
    return float4(clamp(uvVal, 0.0f, 1.0f), 0.0f, 1.0f);
}

fragment float4 fragment_viewfinder_yuv_rgb(
    HCVertexOut in [[stage_in]],
    texture2d<float, access::sample> lumaTex [[texture(0)]],
    texture2d<float, access::sample> chromaTex [[texture(1)]],
    sampler linSamp [[sampler(0)]],
    constant HCWarpUniforms& u [[buffer(0)]]
) {
    float2 uv = in.srcUV;
    const bool inBounds = (uv.x >= 0.0f && uv.x <= 1.0f && uv.y >= 0.0f && uv.y <= 1.0f);
    if (!inBounds) {
        if (u.sharpAndEdge.y < 0.5f) {
            return float4(0.0f, 0.0f, 0.0f, 1.0f);
        }
        uv = mirrorUV(uv);
    }

    const float yVal = lumaTex.sample(linSamp, uv).r;
    const float2 cbcr = chromaTex.sample(linSamp, uv).rg - float2(0.5f, 0.5f);

    // BT.709 Full-Range YCbCr -> RGB
    const float r = yVal + 1.5748f * cbcr.y;
    const float g = yVal - 0.1873f * cbcr.x - 0.4681f * cbcr.y;
    const float b = yVal + 1.8556f * cbcr.x;
    return float4(clamp(float3(r, g, b), 0.0f, 1.0f), 1.0f);
}
