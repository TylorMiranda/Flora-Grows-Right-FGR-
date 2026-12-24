#ifndef FLORA_GROWS_RIGHT_HLSLI
#define FLORA_GROWS_RIGHT_HLSLI

// Lets grass slide along rocks, walls and the ground when wind or characters move it.
// The faces are packed into Position.w and Normal.w by the Flora Grows Right tool (see src/Guard.cpp).
namespace FloraGrowsRight
{
	static const float Reach = 62.0;

	float Room(uint code)
	{
		return code == 31 ? 1e6 : Reach * (code * code) / 961.0;
	}

	float3x3 Basis(VS_INPUT input)
	{
		return float3x3(input.InstanceData2.xyz, input.InstanceData3.xyz,
			float3(input.InstanceData4.x, input.InstanceData2.w, input.InstanceData3.w));
	}

	// moved: where wind and collision put this vertex. origin: what the caller added to InstanceData1.
	float3 Slide(VS_INPUT input, float3 origin, float3 moved)
	{
		const float3x3 basis = Basis(input);
		const float3 fromRoot = mul(basis, input.Position.xyz * (input.InstanceData4.yyy * ScaleMask.xyz + 1.0));
		const float3 rest = input.InstanceData1.xyz + origin + fromRoot;
		float3 move = moved - rest;

		const float packed = input.Position.w;
		if (abs(packed) < 2.0) {
			// Untouched grass: keep it above the ground plane it stands on
			const float3 up = normalize(mul(basis, float3(0, 0, 1)));
			move += up * max(0.0, -dot(move, up) - max(0.0, dot(fromRoot, up)));
			return rest + move;
		}

		const uint raw = asuint(packed);
		const uint bits = (raw & 0x7FFFFF) | ((((raw >> 23) & 0xFF) - 128) << 23) | ((raw >> 31) << 29);
		float3 face = float3(float(bits & 63) / 31.0 - 1.0, float((bits >> 6) & 63) / 31.0 - 1.0, 0.0);
		face.z = 1.0 - abs(face.x) - abs(face.y);
		if (face.z < 0.0)
			face.xy = (1.0 - abs(face.yx)) * float2(face.x < 0.0 ? -1.0 : 1.0, face.y < 0.0 ? -1.0 : 1.0);
		float3 ground = float3((float2((bits >> 17) & 15, (bits >> 21) & 15) / 7.0 - 1.0) * 0.8, 0.0);
		ground.z = sqrt(max(0.04, 1.0 - dot(ground.xy, ground.xy)));
		face = normalize(mul(basis, face));
		ground = normalize(mul(basis, ground));
		const float faceRoom = Room((bits >> 12) & 31);
		const float groundRoom = Room((bits >> 25) & 31);

		// Take out only the part of the movement that would go into the surface
		[unroll] for (int i = 0; i < 3; ++i) {
			move += face * max(0.0, -dot(move, face) - faceRoom);
			move += ground * max(0.0, -dot(move, ground) - groundRoom);
		}
		// Stop short of any other face
		const float leash = round(input.Normal.w * 255.0);
		if (leash < 254.5)
			move *= min(1.0, leash * (Reach / 254.0) / max(length(move), 1e-4));
		return rest + move;
	}
}

#endif
