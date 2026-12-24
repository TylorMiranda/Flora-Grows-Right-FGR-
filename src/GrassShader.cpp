#include "GameFiles.h"
#include <sstream>
#include <stdexcept>

namespace ft
{
	// Each works out how a neighbouring plant would move this point, the same way the shader
	// around it moved the plant's own, then shares the two.
	static const char* const SpringEngine = R"(	[branch] if (FloraGrowsRight::Shares(input)) {
		const VS_INPUT other = FloraGrowsRight::Neighbour(input);
		const float3 atRest = FloraGrowsRight::Rest(input, 0.0);
		const float reach = length(atRest - other.InstanceData1.xyz);
		float3 axis;
		float angle;
		float3 now = atRest + ApplyGrassWindResponse(other, atRest.z, other.InstanceData1.z, reach, currentResponse, flutter.x, axis, angle);
		float3 before = atRest + ApplyGrassWindResponse(other, atRest.z, other.InstanceData1.z, reach, previousResponse, flutter.y, axis, angle);
#ifdef GRASS_COLLISION
		float3 push, previousPush;
		GrassCollision::ApplyDeformation(other, now, before, push, previousPush, axis, angle);
		now += push;
		before += previousPush;
#endif
		msPosition.xyz = FloraGrowsRight::Share(input, msPosition.xyz, now);
		previousMsPosition.xyz = FloraGrowsRight::Share(input, previousMsPosition.xyz, before);
	}
)";
	static const char* const SpringOptimized = R"(	[branch] if (FloraGrowsRight::Shares(input)) {
		const VS_INPUT other = FloraGrowsRight::Neighbour(input);
		const float3 atRest = FloraGrowsRight::Rest(input, origin);
		const float3 root = other.InstanceData1.xyz + origin;
		const float reach = length(atRest - root);
		float3 axis;
		float angle;
		// Wind barely changes between neighbours, so this plant's own reading serves for both
		float3 now = atRest + ApplyGrassWindResponse(other, atRest.z, root.z, reach, record.CurrentWind, record.Flutter.x, axis, angle);
		float3 before = atRest + ApplyGrassWindResponse(other, atRest.z, root.z, reach, record.PreviousWind, record.Flutter.y, axis, angle);
#ifdef GRASS_COLLISION
		const float3 currentRoot = root - FrameBuffer::CameraPosAdjust[0].xyz;
		const float3 previousRoot = root - FrameBuffer::CameraPreviousPosAdjust[0].xyz;
		float4 field = GrassCollision::SampleCurrentDeformation(currentRoot.xy);
		float4 previousField = GrassCollision::SamplePreviousDeformation(previousRoot.xy);
		field.w = smoothstep(GrassCollision::FADE_DISTANCE, 0.0, length(currentRoot));
		previousField.w = smoothstep(GrassCollision::FADE_DISTANCE, 0.0, length(previousRoot));
		float3 push, previousPush;
		GrassCollision::ApplySampledDeformation(other, now, before, root, field, previousField,
			Math::IdentityMatrix, Math::IdentityMatrix, push, previousPush, axis, angle);
		now += push;
		before += previousPush;
#endif
		msPosition.xyz = FloraGrowsRight::Share(input, msPosition.xyz, now);
		previousMsPosition.xyz = FloraGrowsRight::Share(input, previousMsPosition.xyz, before);
	}
)";
	// Community Shaders: the previous position only exists further down, so it is done there
	static const char* const Classic = R"(	float3 previousPressed = 0.0;
	[branch] if (FloraGrowsRight::Shares(input)) {
		const VS_INPUT other = FloraGrowsRight::Neighbour(input);
		const float3 atRest = FloraGrowsRight::Rest(input, 0.0);
		float3 now = atRest + CalculateWindDisplacement(other, WindTimer);
		previousPressed = atRest + CalculateWindDisplacement(other, PreviousWindTimer);
#ifdef GRASS_COLLISION
		float3 push, previousPush;
		GrassCollision::GetDisplacedPosition(other, atRest, push, previousPush);
		now += push;
		previousPressed += previousPush;
#endif
		msPosition.xyz = FloraGrowsRight::Share(input, msPosition.xyz, now);
	}
)";
	static const char* const ClassicBefore = R"(	if (FloraGrowsRight::Shares(input))
		previousMsPosition.xyz = FloraGrowsRight::Share(input, previousMsPosition.xyz, previousPressed);
)";

	std::string PatchGrassShader(const std::string& source)
	{
		if (source.find("FloraGrowsRight") != std::string::npos)
			return source;
		const bool dos = source.find("\r\n") != std::string::npos;
		const std::string end = dos ? "\r\n" : "\n";
		std::istringstream in(source);
		std::string line, out;
		int includes = 0, current = 0, previous = 0;
		while (std::getline(in, line)) {
			if (!line.empty() && line.back() == '\r')
				line.pop_back();
			const auto first = line.find_first_not_of(" \t");
			const std::string code = first == std::string::npos ? "" : line.substr(first);
			const std::string indent = line.substr(0, line.size() - code.size());
			auto insert = [&](const char* text) {
				for (const char* c = text; *c; ++c)
					out += *c == '\n' ? end : std::string(1, *c);
			};
			const bool springs = source.find("ApplyGrassWindResponse") != std::string::npos;
			auto slide = [&](const char* what, const char* origin) {
				out += indent + what + ".xyz = FloraGrowsRight::Slide(input, " + origin + ", " + what + ".xyz);" + end;
			};
			if (code.starts_with("cbuffer cb7") && !includes++)
				out += "#include \"FloraGrowsRight.hlsli\"" + end + end;
			else if (code.starts_with("float4 projSpacePosition = mul(WorldViewProj") && ++current) {
				insert(springs ? SpringEngine : Classic);
				slide("msPosition", "0.0");
			}
			else if (code.starts_with("const float3 eyeRel = msPosition.xyz") && ++current) {
				insert(SpringOptimized);
				slide("msPosition", "origin");
			}
			else if (code.starts_with("vsout.PreviousWorldPosition = mul(") && ++previous) {
				if (!springs)
					insert(ClassicBefore);
				slide("previousMsPosition", "0.0");
			}
			else if (code.starts_with("vsout.PreviousWorldPosition = previousMsPosition") && ++previous)
				slide("previousMsPosition", "origin");
			out += line + end;
		}
		if (includes != 1 || current != 2 || previous != 2)
			throw std::runtime_error("this grass shader is laid out differently; Flora Grows Right needs an update for it");
		return out;
	}
}
