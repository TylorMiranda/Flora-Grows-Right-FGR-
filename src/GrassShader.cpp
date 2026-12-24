#include "GameFiles.h"
#include <sstream>
#include <stdexcept>

namespace ft
{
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
			auto slide = [&](const char* what, const char* origin) {
				out += indent + what + ".xyz = FloraGrowsRight::Slide(input, " + origin + ", " + what + ".xyz);" + end;
			};
			if (code.starts_with("cbuffer cb7") && !includes++)
				out += "#include \"FloraGrowsRight.hlsli\"" + end + end;
			else if (code.starts_with("float4 projSpacePosition = mul(WorldViewProj") && ++current)
				slide("msPosition", "0.0");
			else if (code.starts_with("const float3 eyeRel = msPosition.xyz") && ++current)
				slide("msPosition", "origin");
			else if (code.starts_with("vsout.PreviousWorldPosition = mul(") && ++previous)
				slide("previousMsPosition", "0.0");
			else if (code.starts_with("vsout.PreviousWorldPosition = previousMsPosition") && ++previous)
				slide("previousMsPosition", "origin");
			out += line + end;
		}
		if (includes != 1 || current != 2 || previous != 2)
			throw std::runtime_error("this grass shader is laid out differently; Flora Grows Right needs an update for it");
		return out;
	}
}
