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
		std::uint32_t block{};
		std::array<float, 4> uv{ 0, 0, 1, 1 };  // material offset and scale
		Transform place;      // shape space to plant space
	};

	// All shapes of a plant as one mesh; Mesh::shape says which shape each triangle belongs to.
	Mesh Combine(const std::vector<Shape>& shapes);

	// Throws std::runtime_error with a readable reason when a file cannot be used.
	std::vector<Shape> ReadNif(const std::filesystem::path& file);
	// Copies a mesh file, replacing the geometry of the shapes that ReadNif returned for it.
	// Materials, collision and everything else are kept byte for byte.
	// guards: also store what each vertex slides along. Only for grass, which has no use for the
	// slot; on other plants it is part of the normal mapping.
	void WriteNif(const std::filesystem::path& from, const std::filesystem::path& to, const std::vector<Shape>& shapes, const Mesh& mesh, bool guards = false);
	// Adds the sliding step to a Community Shaders or Open Shaders RunGrass.hlsl, given its text.
	// Throws if the shader is laid out differently from what is expected.
	std::string PatchGrassShader(const std::string& source);
	AlphaMap ReadAlpha(const std::filesystem::path& file, std::uint8_t threshold, int maxSize = 2048);
}
