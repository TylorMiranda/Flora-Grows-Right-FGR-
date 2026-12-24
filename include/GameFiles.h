// Readers for Skyrim SE meshes (.nif) and textures (.dds).
#pragma once
#include "FoliageTrim.h"
#include <filesystem>
#include <string>

namespace ft
{
	struct Shape
	{
		std::string texture;  // diffuse path as written in the mesh
		std::uint8_t threshold{ 128 };
		Mesh mesh;            // in the plant's own space
	};

	// Throws std::runtime_error with a readable reason when a file cannot be used.
	std::vector<Shape> ReadNif(const std::filesystem::path& file);
	AlphaMap ReadAlpha(const std::filesystem::path& file, std::uint8_t threshold, int maxSize = 512);
}
