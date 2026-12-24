#include "GameFiles.h"
#include <algorithm>
#include <cstring>
#include <fstream>
#include <stdexcept>

#define BCDEC_IMPLEMENTATION
#include "bcdec.h"

namespace ft
{
	namespace
	{
		std::vector<std::uint8_t> Load(const std::filesystem::path& file)
		{
			std::ifstream in(file, std::ios::binary);
			if (!in)
				throw std::runtime_error("cannot open file");
			return { std::istreambuf_iterator<char>(in), {} };
		}

		struct Reader
		{
			const std::uint8_t* data;
			std::size_t size, at{};
			void Need(std::size_t n) const
			{
				if (n > size - at)
					throw std::runtime_error("file is cut short or not the expected format");
			}
			template <class T> T Get()
			{
				Need(sizeof(T));
				T v;
				std::memcpy(&v, data + at, sizeof(T));
				at += sizeof(T);
				return v;
			}
			void Skip(std::size_t n) { Need(n); at += n; }
			std::string Text(std::size_t n)
			{
				Need(n);
				std::string s(reinterpret_cast<const char*>(data + at), n);
				at += n;
				while (!s.empty() && s.back() == '\0')
					s.pop_back();
				return s;
			}
		};

		float Half(std::uint16_t h)
		{
			const int e = h >> 10 & 31, m = h & 1023;
			const float v = e == 0 ? std::ldexp(float(m), -24) : std::ldexp(float(m + 1024), e - 25);
			return h & 0x8000 ? -v : v;
		}

		struct Object { Transform local; std::uint32_t flags{}; };

		Object ReadObject(Reader& r)
		{
			Object o;
			r.Skip(4);
			r.Skip(std::size_t(r.Get<std::uint32_t>()) * 4 + 4);
			o.flags = r.Get<std::uint32_t>();
			o.local.move = r.Get<Vec3>();
			o.local.rot = r.Get<std::array<Vec3, 3>>();
			o.local.scale = r.Get<float>();
			r.Skip(4);
			return o;
		}

		Transform Join(const Transform& a, const Transform& b)
		{
			Transform r;
			for (int i = 0; i < 3; ++i)
				r.rot[i] = b.rot[0] * a.rot[i].x + b.rot[1] * a.rot[i].y + b.rot[2] * a.rot[i].z;
			r.move = a.Apply(b.move);
			r.scale = a.scale * b.scale;
			return r;
		}
	}

	std::vector<Shape> ReadNif(const std::filesystem::path& file)
	{
		const auto bytes = Load(file);
		Reader r{ bytes.data(), bytes.size() };
		while (r.Get<char>() != '\n') {}
		if (r.Get<std::uint32_t>() != 0x14020007)
			throw std::runtime_error("not a Skyrim mesh");
		r.Skip(5);
		const auto count = r.Get<std::uint32_t>();
		if (r.Get<std::uint32_t>() != 100)
			throw std::runtime_error("old Skyrim (LE) mesh; convert it to SE format first");
		for (int i = 0; i < 3; ++i)
			r.Skip(r.Get<std::uint8_t>());
		std::vector<std::string> types(r.Get<std::uint16_t>());
		for (auto& t : types)
			t = r.Text(r.Get<std::uint32_t>());
		r.Need(std::size_t(count) * 6);
		std::vector<std::uint16_t> kind(count);
		for (auto& k : kind)
			k = r.Get<std::uint16_t>() & 0x7FFF;
		std::vector<std::uint32_t> length(count);
		for (auto& l : length)
			l = r.Get<std::uint32_t>();
		const auto strings = r.Get<std::uint32_t>();
		r.Skip(4);
		for (std::uint32_t i = 0; i < strings; ++i)
			r.Skip(r.Get<std::uint32_t>());
		r.Skip(std::size_t(r.Get<std::uint32_t>()) * 4);
		std::vector<std::size_t> start(count);
		for (std::uint32_t i = 0; i < count; ++i) {
			start[i] = r.at;
			r.Skip(length[i]);
		}
		auto type = [&](std::int32_t b) { return b >= 0 && std::uint32_t(b) < count && kind[b] < types.size() ? types[kind[b]] : std::string(); };
		auto block = [&](std::int32_t b) { return Reader{ bytes.data() + start[b], length[b] }; };

		std::vector<Shape> shapes;
		auto readShape = [&](std::int32_t id, const Transform& parent) {
			auto b = block(id);
			const auto object = ReadObject(b);
			if (object.flags & 1)  // hidden
				return;
			const auto place = Join(parent, object.local);
			b.Skip(16 + 4);
			const auto shader = b.Get<std::int32_t>(), blend = b.Get<std::int32_t>();
			const auto layout = b.Get<std::uint64_t>();
			const auto triangles = b.Get<std::uint16_t>(), vertices = b.Get<std::uint16_t>();
			if (!b.Get<std::uint32_t>())
				return;
			Shape s;
			float du = 0, dv = 0, su = 1, sv = 1;
			bool tested = false;
			if (type(blend) == "NiAlphaProperty") {
				auto p = block(blend);
				p.Skip(4);
				p.Skip(std::size_t(p.Get<std::uint32_t>()) * 4 + 4);
				tested = p.Get<std::uint16_t>() & 0x201;  // blended or tested
				s.threshold = std::max<std::uint8_t>(p.Get<std::uint8_t>(), 1);
			}
			if (type(shader) == "BSLightingShaderProperty") {
				auto p = block(shader);
				p.Skip(8);
				p.Skip(std::size_t(p.Get<std::uint32_t>()) * 4 + 4 + 8);
				du = p.Get<float>(), dv = p.Get<float>(), su = p.Get<float>(), sv = p.Get<float>();
				if (const auto set = p.Get<std::int32_t>(); type(set) == "BSShaderTextureSet") {
					auto t = block(set);
					if (t.Get<std::uint32_t>())
						s.texture = t.Text(t.Get<std::uint32_t>());
				}
			}
			const std::size_t stride = (layout & 15) * 4;
			auto offset = [&](int nibble) { return std::size_t(layout >> (nibble * 4) & 15) * 4; };
			auto has = [&](int bit) { return (layout >> (44 + bit) & 1) != 0; };
			b.Need(stride * vertices);
			for (int i = 0; i < vertices; ++i) {
				Reader v{ b.data + b.at, stride };
				Vertex out;
				out.pos = place.Apply(v.Get<Vec3>());
				if (has(1)) {
					v.at = offset(2);
					out.u = Half(v.Get<std::uint16_t>()) * su + du;
					out.v = Half(v.Get<std::uint16_t>()) * sv + dv;
				}
				if (has(3)) {
					v.at = offset(4);
					const auto n = v.Get<std::array<std::uint8_t, 3>>();
					const Vec3 d{ n[0] / 127.5f - 1, n[1] / 127.5f - 1, n[2] / 127.5f - 1 };
					out.normal = { Dot(place.rot[0], d), Dot(place.rot[1], d), Dot(place.rot[2], d) };
				}
				if (has(5)) {
					v.at = offset(6);
					const auto c = v.Get<std::array<std::uint8_t, 4>>();
					for (int k = 0; k < 4; ++k)
						out.color[k] = c[k] / 255.f;
				}
				s.mesh.vertices.push_back(out);
				b.at += stride;
			}
			for (int i = 0; i < triangles; ++i) {
				const auto t = b.Get<std::array<std::uint16_t, 3>>();
				for (auto k : t)
					if (k >= vertices)
						throw std::runtime_error("mesh points at vertices it does not have");
				s.mesh.triangles.push_back({ t[0], t[1], t[2] });
				s.mesh.alphaTested.push_back(tested);
			}
			shapes.push_back(std::move(s));
		};
		auto visit = [&](auto& self, std::int32_t id, const Transform& parent, int depth) -> void {
			const auto t = type(id);
			if (depth > 32)
				throw std::runtime_error("mesh nodes loop back on themselves");
			if (t == "BSTriShape" || t == "BSMeshLODTriShape" || t == "BSSubIndexTriShape")
				readShape(id, parent);
			else if (t.size() > 4 && t.ends_with("Node")) {
				auto b = block(id);
				const auto place = Join(parent, ReadObject(b).local);
				const auto children = b.Get<std::uint32_t>();
				b.Need(std::size_t(children) * 4);
				for (std::uint32_t i = 0; i < children; ++i)
					self(self, b.Get<std::int32_t>(), place, depth + 1);
			}
		};
		// The game ignores the root's own transform on placed objects
		if (type(0).ends_with("Node")) {
			auto b = block(0);
			ReadObject(b);
			const auto children = b.Get<std::uint32_t>();
			b.Need(std::size_t(children) * 4);
			for (std::uint32_t i = 0; i < children; ++i)
				visit(visit, b.Get<std::int32_t>(), {}, 1);
		} else
			visit(visit, 0, {}, 0);
		return shapes;
	}

	AlphaMap ReadAlpha(const std::filesystem::path& file, std::uint8_t threshold, int maxSize)
	{
		const auto bytes = Load(file);
		Reader r{ bytes.data(), bytes.size() };
		if (r.Get<std::uint32_t>() != 0x20534444)
			throw std::runtime_error("not a DDS texture");
		r.Skip(8);
		int height = r.Get<std::int32_t>(), width = r.Get<std::int32_t>();
		if (width <= 0 || height <= 0 || width > 16384 || height > 16384)
			throw std::runtime_error("texture size makes no sense");
		r.Skip(8);
		const int mips = std::max(1, r.Get<std::int32_t>());
		r.at = 84;
		const auto code = r.Text(4);
		const auto bits = r.Get<std::uint32_t>();
		r.at = 104;
		const auto alphaMask = r.Get<std::uint32_t>();
		r.at = 128;
		int format = code == "DXT1" ? 1 : code == "DXT3" ? 2 : code == "DXT5" ? 3 : code.empty() && bits == 32 && alphaMask == 0xFF000000 ? 0 : -1;
		if (code == "DX10") {
			const auto dxgi = r.Get<std::uint32_t>();
			r.Skip(16);
			format = dxgi >= 70 && dxgi <= 72 ? 1 : dxgi >= 73 && dxgi <= 75 ? 2 : dxgi >= 76 && dxgi <= 78 ? 3 : dxgi >= 97 && dxgi <= 99 ? 7 : (dxgi >= 27 && dxgi <= 29) || dxgi == 87 || dxgi == 91 ? 0 : -1;
		}
		if (format < 0)
			throw std::runtime_error("texture format not supported");
		const std::size_t blockSize = format == 1 ? 8 : 16;
		auto bytesFor = [&](int w, int h) { return format ? std::size_t((w + 3) / 4) * ((h + 3) / 4) * blockSize : std::size_t(w) * h * 4; };
		for (int m = 1; m < mips && std::max(width, height) > maxSize; ++m) {
			r.Skip(bytesFor(width, height));
			width = std::max(1, width / 2);
			height = std::max(1, height / 2);
		}
		r.Need(bytesFor(width, height));
		AlphaMap map{ width, height, std::vector<std::uint8_t>(std::size_t(width) * height), threshold };
		const auto* src = r.data + r.at;
		if (!format) {
			for (std::size_t i = 0; i < map.texels.size(); ++i)
				map.texels[i] = src[i * 4 + 3];
			return map;
		}
		for (int y = 0; y < height; y += 4)
			for (int x = 0; x < width; x += 4, src += blockSize) {
				std::uint8_t rgba[64];
				format == 1 ? bcdec_bc1(src, rgba, 16) : format == 2 ? bcdec_bc2(src, rgba, 16) : format == 3 ? bcdec_bc3(src, rgba, 16) : bcdec_bc7(src, rgba, 16);
				for (int j = 0; j < 4 && y + j < height; ++j)
					for (int i = 0; i < 4 && x + i < width; ++i)
						map.texels[std::size_t(y + j) * width + x + i] = rgba[(j * 4 + i) * 4 + 3];
			}
		return map;
	}
}
