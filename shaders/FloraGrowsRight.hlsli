#ifndef FLORA_GROWS_RIGHT_HLSLI
#define FLORA_GROWS_RIGHT_HLSLI

// Lets grass slide along rocks, walls and the ground when wind or characters move it, and lets
// neighbouring plants press on each other and move together. The data is packed into Position.w and Normal.w by the Flora Grows Right tool (see src/Guard.cpp).
namespace FloraGrowsRight
{
	static const float Reach = 62.0;
	static const float FarRoot = 96.0;

	float Room(uint code)
	{
		return code == 31 ? 1e6 : Reach * (code * code) / 961.0;
	}

	float3x3 Basis(VS_INPUT input)
	{
		return float3x3(input.InstanceData2.xyz, input.InstanceData3.xyz,
			float3(input.InstanceData4.x, input.InstanceData2.w, input.InstanceData3.w));
	}

	float3 Rest(VS_INPUT input, float3 origin)
	{
		return input.InstanceData1.xyz + origin + mul(Basis(input), input.Position.xyz * (input.InstanceData4.yyy * ScaleMask.xyz + 1.0));
	}

	// Slope under the plant, from the two 4-bit parts of its normal
	float3 Slope(VS_INPUT input, uint x, uint y)
	{
		float3 ground = float3((float2(x & 15, y & 15) / 7.0 - 1.0) * 0.8, 0.0);
		ground.z = sqrt(max(0.04, 1.0 - dot(ground.xy, ground.xy)));
		return normalize(mul(Basis(input), ground));
	}

	uint Exponent(VS_INPUT input)
	{
		return (asuint(input.Position.w) >> 23) & 0xFF;
	}

	// Is this point close to another plant that also moves?
	bool Shares(VS_INPUT input)
	{
		return Exponent(input) >= 192;
	}

	// The same point of space, but as part of that other plant: its root and its wind weight
	VS_INPUT Neighbour(VS_INPUT input)
	{
		const uint raw = asuint(input.Position.w);
		const float2 root = float2(float(Exponent(input)) - 192.0, float(raw & 63)) * (FarRoot / 30.0) - FarRoot;
		const float3 ground = Slope(input, raw >> 6, raw >> 10);
		VS_INPUT other = input;
		other.InstanceData1.xyz += float3(root, -dot(ground.xy, root) / max(0.2, ground.z));
		other.Color.w = float(uint(round(input.Normal.w * 255.0)) & 15) / 15.0;
		other.Position.z = (Rest(input, 0.0).z - other.InstanceData1.z) / max(0.01, input.InstanceData4.y * ScaleMask.z + 1.0);
		return other;
	}

	// Two plants that touch both end up halfway between what each would have done alone
	float3 Share(VS_INPUT input, float3 moved, float3 neighbourMoved)
	{
		const uint raw = asuint(input.Position.w);
		return lerp(moved, neighbourMoved, float(((raw >> 19) & 15) | ((raw >> 31) << 4)) / 62.0);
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
		const uint byte = (uint)round(input.Normal.w * 255.0);
		if (Shares(input)) {
			const float3 slope = Slope(input, raw >> 6, raw >> 10);
			move += slope * max(0.0, -dot(move, slope) - Room((raw >> 14) & 31));
			const uint free = byte >> 4;
			if (free < 15)
				move *= min(1.0, Reach * (free * free) / 225.0 / max(length(move), 1e-4));
			return rest + move;
		}
		const uint bits = (raw & 0x7FFFFF) | ((((raw >> 23) & 0xFF) - 128) << 23) | ((raw >> 31) << 29);
		float3 face = float3(float(bits & 63) / 31.0 - 1.0, float((bits >> 6) & 63) / 31.0 - 1.0, 0.0);
		face.z = 1.0 - abs(face.x) - abs(face.y);
		if (face.z < 0.0)
			face.xy = (1.0 - abs(face.yx)) * float2(face.x < 0.0 ? -1.0 : 1.0, face.y < 0.0 ? -1.0 : 1.0);
		const float3 ground = Slope(input, bits >> 17, bits >> 21);
		face = normalize(mul(basis, face));
		const float faceRoom = Room((bits >> 12) & 31);
		const float groundRoom = Room((bits >> 25) & 31);

		// Take out only the part of the movement that would go into the surface
		[unroll] for (int i = 0; i < 3; ++i) {
			move += face * max(0.0, -dot(move, face) - faceRoom);
			move += ground * max(0.0, -dot(move, ground) - groundRoom);
		}
		// Stop short of any other face
		if (byte < 255)
			move *= min(1.0, byte * (Reach / 254.0) / max(length(move), 1e-4));
		return rest + move;
	}
}

#endif
