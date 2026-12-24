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

		std::uint16_t ToHalf(float f)
		{
			const std::uint16_t sign = std::signbit(f) ? 0x8000 : 0;
			f = std::fabs(f);
			if (f >= 65504)
				return sign | 0x7BFF;
			if (f < 6.103515625e-5f)
				return sign | std::uint16_t(std::lround(std::ldexp(f, 24)));
			int e;
			const float m = std::frexp(f, &e);  // 0.5 to 1
			return sign | std::uint16_t(((e + 14) << 10) + std::lround((m * 2 - 1) * 1024));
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

	namespace
	{
		struct Nif
		{
			std::vector<std::uint8_t> bytes;
			std::vector<std::string> types;
			std::vector<std::uint16_t> kind;
			std::vector<std::uint32_t> length;
			std::vector<std::size_t> start;
			std::size_t lengthsAt{}, end{};

			std::string Type(std::int32_t b) const { return b >= 0 && std::size_t(b) < kind.size() && kind[b] < types.size() ? types[kind[b]] : std::string(); }
			Reader Block(std::int32_t b) const { return Reader{ bytes.data() + start[b], length[b] }; }
		};

		Nif Open(const std::filesystem::path& file)
		{
			Nif f;
			f.bytes = Load(file);
			Reader r{ f.bytes.data(), f.bytes.size() };
			while (r.Get<char>() != '\n') {}
			if (r.Get<std::uint32_t>() != 0x14020007)
				throw std::runtime_error("not a Skyrim mesh");
			r.Skip(5);
			const auto count = r.Get<std::uint32_t>();
			if (r.Get<std::uint32_t>() != 100)
				throw std::runtime_error("old Skyrim (LE) mesh; convert it to SE format first");
			for (int i = 0; i < 3; ++i)
				r.Skip(r.Get<std::uint8_t>());
			f.types.resize(r.Get<std::uint16_t>());
			for (auto& t : f.types)
				t = r.Text(r.Get<std::uint32_t>());
			r.Need(std::size_t(count) * 6);
			for (std::uint32_t i = 0; i < count; ++i)
				f.kind.push_back(r.Get<std::uint16_t>() & 0x7FFF);
			f.lengthsAt = r.at;
			for (std::uint32_t i = 0; i < count; ++i)
				f.length.push_back(r.Get<std::uint32_t>());
			const auto strings = r.Get<std::uint32_t>();
			r.Skip(4);
			for (std::uint32_t i = 0; i < strings; ++i)
				r.Skip(r.Get<std::uint32_t>());
			r.Skip(std::size_t(r.Get<std::uint32_t>()) * 4);
			for (auto l : f.length) {
				f.start.push_back(r.at);
				r.Skip(l);
			}
			f.end = r.at;
			if (f.length.empty())
				throw std::runtime_error("mesh is empty");
			return f;
		}
	}

	std::vector<Shape> ReadNif(const std::filesystem::path& file)
	{
		const auto nif = Open(file);
		auto type = [&](std::int32_t b) { return nif.Type(b); };
		auto block = [&](std::int32_t b) { return nif.Block(b); };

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
			s.block = std::uint32_t(id);
			s.place = place;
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
				if (su == 0 || sv == 0)
					su = sv = 1;
				s.uv = { du, dv, su, sv };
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
					out.normal = place.Turn(d);
				}
				if (has(3) && has(4)) {
					Vec3 b1;
					v.at = 12;
					b1.x = v.Get<float>();
					v.at = offset(4) + 3;
					const auto byte = v.Get<std::uint8_t>();
					b1.y = byte / 127.5f - 1;
					if (std::fabs(b1.x) >= 2) {  // already carries a guard
						out.guard = b1.x;
						out.leash = byte;
						b1.x = b1.y = 0;
					}
					v.at = offset(5);
					const auto t = v.Get<std::array<std::uint8_t, 4>>();
					out.tangent = place.Turn({ t[0] / 127.5f - 1, t[1] / 127.5f - 1, t[2] / 127.5f - 1 });
					b1.z = t[3] / 127.5f - 1;
					out.bitangent = place.Turn(b1);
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

	Mesh Combine(const std::vector<Shape>& shapes)
	{
		if (shapes.size() > 255)
			throw std::runtime_error("mesh has too many shapes");
		Mesh all;
		for (std::size_t i = 0; i < shapes.size(); ++i) {
			const auto& m = shapes[i].mesh;
			const auto base = std::uint32_t(all.vertices.size());
			all.vertices.insert(all.vertices.end(), m.vertices.begin(), m.vertices.end());
			for (auto t : m.triangles) {
				all.triangles.push_back({ t[0] + base, t[1] + base, t[2] + base });
				all.shape.push_back(std::uint8_t(i));
			}
			all.alphaTested.insert(all.alphaTested.end(), m.alphaTested.begin(), m.alphaTested.end());
		}
		return all;
	}

	void WriteNif(const std::filesystem::path& from, const std::filesystem::path& to, const std::vector<Shape>& shapes, const Mesh& mesh, bool guards)
	{
		const auto nif = Open(from);
		std::vector<std::vector<std::uint8_t>> replaced(nif.length.size());
		for (std::size_t s = 0; s < shapes.size(); ++s) {
			const auto& place = shapes[s].place;
			const auto id = shapes[s].block;
			auto r = nif.Block(std::int32_t(id));
			ReadObject(r);
			const auto boundAt = r.at;
			r.Skip(16 + 12);
			const auto layout = r.Get<std::uint64_t>();
			const auto countsAt = r.at;
			const auto oldTriangles = r.Get<std::uint16_t>(), oldVertices = r.Get<std::uint16_t>();
			r.Skip(4);
			const std::size_t stride = (layout & 15) * 4;
			r.Skip(stride * oldVertices + std::size_t(oldTriangles) * 6);
			const auto tailAt = r.at;
			auto offset = [&](int nibble) { return std::size_t(layout >> (nibble * 4) & 15) * 4; };
			auto has = [&](int bit) { return (layout >> (44 + bit) & 1) != 0; };
			if (has(6) || has(2) || has(7) || has(8))
				throw std::runtime_error("vertex layout not supported for writing");

			std::vector<std::uint32_t> to(mesh.vertices.size(), 0xFFFFFFFF);
			std::vector<std::uint8_t> vertexData;
			std::vector<std::array<std::uint16_t, 3>> triangles;
			Vec3 low{ 1e30f, 1e30f, 1e30f }, high{ -1e30f, -1e30f, -1e30f };
			std::vector<Vec3> placed;
			auto back = [&](Vec3 v) { return place.rot[0] * v.x + place.rot[1] * v.y + place.rot[2] * v.z; };
			auto add = [&](const Vertex& v) {
				std::vector<std::uint8_t> b(stride, 0);
				auto put = [&](std::size_t at, const auto& value) { std::memcpy(b.data() + at, &value, sizeof(value)); };
				auto unit = [](float x) { return std::uint8_t(std::clamp(std::lround((x + 1) * 127.5f), 0l, 255l)); };
				const auto p = back(v.pos - place.move) * (1 / place.scale);
				placed.push_back(p);
				low = { std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z) };
				high = { std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z) };
				put(0, p);
				if (has(1))
					put(offset(2), std::array{ ToHalf((v.u - shapes[s].uv[0]) / shapes[s].uv[2]), ToHalf((v.v - shapes[s].uv[1]) / shapes[s].uv[3]) });
				if (has(3)) {
					const auto n = back(v.normal), t = back(v.tangent), k = back(v.bitangent);
					put(offset(4), std::array{ unit(n.x), unit(n.y), unit(n.z), unit(k.y) });
					if (has(4)) {
						put(12, k.x);
						put(offset(5), std::array{ unit(t.x), unit(t.y), unit(t.z), unit(k.z) });
					}
				}
				if (guards && v.guard != 0 && (!has(1) || offset(2) >= 16) && has(3) && offset(4) >= 16) {
					put(12, v.guard);
					put(offset(4) + 3, v.leash);
				}
				if (has(5))
					for (int c = 0; c < 4; ++c)
						b[offset(6) + c] = std::uint8_t(std::clamp(std::lround(v.color[c] * 255), 0l, 255l));
				vertexData.insert(vertexData.end(), b.begin(), b.end());
			};
			for (std::size_t t = 0; t < mesh.triangles.size(); ++t) {
				if (mesh.shape[t] != s)
					continue;
				auto& out = triangles.emplace_back();
				for (int k = 0; k < 3; ++k) {
					auto& index = to[mesh.triangles[t][k]];
					if (index == 0xFFFFFFFF) {
						index = std::uint32_t(placed.size());
						add(mesh.vertices[mesh.triangles[t][k]]);
					}
					out[k] = std::uint16_t(index);
				}
			}
			if (triangles.empty()) {  // the game expects some geometry, so leave one invisible speck
				for (int k = 0; k < 3; ++k)
					add(shapes[s].mesh.vertices.empty() ? Vertex{} : shapes[s].mesh.vertices[0]);
				triangles.push_back({ 0, 1, 2 });
			}
			if (placed.size() > 65535 || triangles.size() > 65535)
				throw std::runtime_error("result is too detailed for one Skyrim shape");

			const Vec3 centre = (low + high) * 0.5f;
			float radius = 0;
			for (auto p : placed)
				radius = std::max(radius, Length(p - centre));
			auto& b = replaced[id];
			const auto* original = nif.bytes.data() + nif.start[id];
			b.assign(original, original + countsAt);
			std::memcpy(b.data() + boundAt, &centre, 12);
			std::memcpy(b.data() + boundAt + 12, &radius, 4);
			auto append = [&](const void* data, std::size_t n) { b.insert(b.end(), static_cast<const std::uint8_t*>(data), static_cast<const std::uint8_t*>(data) + n); };
			const auto nt = std::uint16_t(triangles.size()), nv = std::uint16_t(placed.size());
			const auto size = std::uint32_t(vertexData.size() + triangles.size() * 6);
			append(&nt, 2);
			append(&nv, 2);
			append(&size, 4);
			append(vertexData.data(), vertexData.size());
			append(triangles.data(), triangles.size() * 6);
			auto tail = nif.Block(std::int32_t(id));
			tail.at = tailAt;
			if (nif.length[id] - tailAt >= 4 && tail.Get<std::uint32_t>() != 0)
				throw std::runtime_error("shape carries particle data, which cannot be rebuilt");
			append(original + tailAt, nif.length[id] - tailAt);
		}
		auto head = std::vector<std::uint8_t>(nif.bytes.begin(), nif.bytes.begin() + std::ptrdiff_t(nif.start[0]));
		for (std::size_t i = 0; i < replaced.size(); ++i)
			if (!replaced[i].empty()) {
				const auto size = std::uint32_t(replaced[i].size());
				std::memcpy(head.data() + nif.lengthsAt + i * 4, &size, 4);
			}
		std::ofstream out(to, std::ios::binary);
		auto write = [&](const std::uint8_t* data, std::size_t n) { out.write(reinterpret_cast<const char*>(data), std::streamsize(n)); };
		write(head.data(), head.size());
		for (std::size_t i = 0; i < replaced.size(); ++i)
			replaced[i].empty() ? write(nif.bytes.data() + nif.start[i], nif.length[i]) : write(replaced[i].data(), replaced[i].size());
		write(nif.bytes.data() + nif.end, nif.bytes.size() - nif.end);
		out.close();
		if (!out)
			throw std::runtime_error("cannot write file");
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
