#include "FoliageTrim.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <map>

namespace ft
{
	// Stored as a float of size 2 or more. Ordinary meshes only have -1 to 1 in this slot.
	// Near a face, 30 bits: face direction 6+6, face room 5, ground direction 4+4, ground room 5.
	// The byte holds the leash. Exponents 128 to 191.
	// Near another plant: its root across 6 (as the exponent, 192 to 252) and up 6, ground as
	// above, share 5. The byte holds its weight 4 and the leash 4.
	static std::uint32_t Room(float room) { return std::uint32_t(std::sqrt(std::clamp(room / Guard::Reach, 0.f, 1.f)) * 31); }
	static float Room(std::uint32_t code) { return code == 31 ? 1e6f : Guard::Reach * code * code / 961.f; }

	float Guard::Pack() const
	{
		auto grid = [](float x, float range, int top) { return std::uint32_t(std::clamp(std::lround((x / range + 1) * 0.5f * top), 0l, long(top))); };
		if (shares) {
			const std::uint32_t bits = grid(rootY, FarRoot, 60) | grid(ground.x, 0.8f, 14) << 6 | grid(ground.y, 0.8f, 14) << 10 | Room(groundRoom) << 14 | std::uint32_t(std::lround(std::clamp(share, 0.f, 0.5f) * 62)) << 19;
			return std::bit_cast<float>((bits >> 23) << 31 | (grid(rootX, FarRoot, 60) + 192) << 23 | (bits & 0x7FFFFF));
		}
		const float sum = std::max(1e-6f, std::fabs(face.x) + std::fabs(face.y) + std::fabs(face.z));
		float x = face.x / sum, y = face.y / sum;
		if (face.z < 0) {
			const float fold = (1 - std::fabs(y)) * (x < 0 ? -1 : 1);
			y = (1 - std::fabs(x)) * (y < 0 ? -1 : 1);
			x = fold;
		}
		const std::uint32_t bits = grid(x, 1, 62) | grid(y, 1, 62) << 6 | Room(faceRoom) << 12 | grid(ground.x, 0.8f, 14) << 17 | grid(ground.y, 0.8f, 14) << 21 | Room(groundRoom) << 25;
		return std::bit_cast<float>((bits >> 29) << 31 | (((bits >> 23) & 63) + 128) << 23 | (bits & 0x7FFFFF));
	}

	std::uint8_t Guard::PackLeash() const
	{
		if (shares)
			return std::uint8_t(std::lround(std::clamp(weight, 0.f, 1.f) * 15) | (leash >= Reach ? 15 : long(std::sqrt(std::max(0.f, leash) / Reach) * 15)) << 4);
		return leash >= Reach ? 255 : std::uint8_t(std::max(0.f, leash) / Reach * 254);
	}

	Guard Guard::Unpack(float packed, std::uint8_t leash)
	{
		Guard g;
		const auto raw = std::bit_cast<std::uint32_t>(packed);
		if (!(std::fabs(packed) >= 2))
			return g;
		auto slope = [&](std::uint32_t x, std::uint32_t y) {
			g.ground = { ((x & 15) / 7.f - 1) * 0.8f, ((y & 15) / 7.f - 1) * 0.8f, 0 };
			g.ground.z = std::sqrt(std::max(0.04f, 1 - Dot(g.ground, g.ground)));
		};
		if (const auto exponent = raw >> 23 & 0xFF; exponent >= 192) {
			g.shares = true;
			g.rootX = float(exponent - 192) * FarRoot / 30 - FarRoot;
			g.rootY = float(raw & 63) * FarRoot / 30 - FarRoot;
			slope(raw >> 6, raw >> 10);
			g.groundRoom = Room(raw >> 14 & 31);
			g.share = float((raw >> 19 & 15) | (raw >> 31) << 4) / 62;
			g.weight = float(leash & 15) / 15;
			const int free = leash >> 4;
			g.leash = free == 15 ? 1e6f : Reach * free * free / 225.f;
			g.face = { 0, 0, 1 };
			g.faceRoom = 1e6f;
			return g;
		}
		g.leash = leash == 255 ? 1e6f : leash * Reach / 254;
		const std::uint32_t bits = (raw & 0x7FFFFF) | ((raw >> 23 & 0xFF) - 128) << 23 | (raw >> 31) << 29;
		Vec3 f{ (bits & 63) / 31.f - 1, (bits >> 6 & 63) / 31.f - 1, 0 };
		f.z = 1 - std::fabs(f.x) - std::fabs(f.y);
		if (f.z < 0) {
			const float x = (1 - std::fabs(f.y)) * (f.x < 0 ? -1 : 1);
			f.y = (1 - std::fabs(f.x)) * (f.y < 0 ? -1 : 1);
			f.x = x;
		}
		g.face = f * (1 / Length(f));
		g.faceRoom = Room(bits >> 12 & 31);
		slope(bits >> 17, bits >> 21);
		g.groundRoom = Room(bits >> 25 & 31);
		return g;
	}

	Vec3 Guard::Root(const Transform& transform) const
	{
		const Vec3 n = transform.Turn(ground);  // the neighbour stands on the same slope
		return transform.move + Vec3{ rootX, rootY, -(n.x * rootX + n.y * rootY) / std::max(0.2f, n.z) };
	}

	Vec3 Guard::Slide(Vec3 move, const Transform& transform) const
	{
		const Vec3 f = transform.Turn(face), g = transform.Turn(ground);
		for (int i = 0; i < 3; ++i) {
			move = move + f * std::max(0.f, -Dot(move, f) - faceRoom);
			move = move + g * std::max(0.f, -Dot(move, g) - groundRoom);
		}
		const float far = Length(move);
		return far > leash ? move * (leash / far) : move;
	}

	static Guard Look(const Transform& transform, const Obstacles& solid, Vec3 w)
	{
		Guard g;
		Vec3 at, n{ 0, 0, 1 };
		float height;
		g.face = g.ground = transform.TurnBack(n);
		if (solid.Nearest(w, Guard::Reach, at, n)) {
			g.face = transform.TurnBack(n);
			g.faceRoom = std::max(0.f, Length(w - at) - 0.3f);
			// Small bumps on the same face do not hold it back
			g.leash = solid.NearestBeyond(w, Guard::Reach, at + n, n) - 0.3f;
		}
		if (solid.Ground(w.x, w.y, height, n)) {
			g.ground = transform.TurnBack(n);
			g.groundRoom = std::max(0.f, (w.z - height) * n.z - 0.3f);
		}
		return g;
	}

	bool AddGuards(Mesh& mesh, const Transform& transform, const Obstacles& solid, const std::vector<Tissue>& neighbours)
	{
		bool any = false;
		// Neighbouring tissue by block, to look only at what is close
		constexpr float block = Guard::Together;
		auto key = [](Vec3 p) { return std::array{ int(std::floor(p.x / block)), int(std::floor(p.y / block)), int(std::floor(p.z / block)) }; };
		std::map<std::array<int, 3>, std::vector<std::uint32_t>> blocks;
		for (std::uint32_t i = 0; i < neighbours.size(); ++i)
			blocks[key((neighbours[i].at[0] + neighbours[i].at[1] + neighbours[i].at[2]) * (1 / 3.f))].push_back(i);
		auto look = [&](Vec3 model) {
			const Vec3 w = transform.Apply(model);
			auto g = Look(transform, solid, w);
			float best = std::min(Guard::Together, g.faceRoom);
			const Tissue* near = nullptr;
			const auto k = key(w);
			for (int x = -1; x <= 1; ++x)
				for (int y = -1; y <= 1; ++y)
					for (int z = -1; z <= 1; ++z)
						if (const auto it = blocks.find({ k[0] + x, k[1] + y, k[2] + z }); it != blocks.end())
							for (auto i : it->second) {
								const auto& t = neighbours[i];
								const float d = std::min({ Length(t.at[0] - w), Length(t.at[1] - w), Length(t.at[2] - w), Length((t.at[0] + t.at[1] + t.at[2]) * (1 / 3.f) - w) });
								if (d < best && std::fabs(t.root.x - transform.move.x) <= Guard::FarRoot && std::fabs(t.root.y - transform.move.y) <= Guard::FarRoot) {
									best = d;
									near = &t;
								}
							}
			if (near) {
				g.shares = true;
				g.rootX = near->root.x - transform.move.x;
				g.rootY = near->root.y - transform.move.y;
				g.weight = near->weight;
				// The gap can only close by the part of the movement that is not shared, which
				// vanishes well before they touch
				g.share = 0.5f * (1 - best * best / (Guard::Together * Guard::Together));
				g.leash = std::min(g.leash, g.faceRoom);
			}
			return g;
		};
		std::vector<Guard> guards;
		for (const auto& v : mesh.vertices) {
			guards.push_back(look(v.pos));
			any |= guards.back().shares || guards.back().faceRoom < Guard::Reach;
		}
		// The middle of a leaf must stay clear too, so its corners share what the middle meets
		std::map<std::pair<std::uint32_t, std::uint32_t>, Guard> halfway;  // triangles share their edges
		if (any)
			for (const auto& t : mesh.triangles) {
				const Vec3 a = mesh.vertices[t[0]].pos, b = mesh.vertices[t[1]].pos, c = mesh.vertices[t[2]].pos;
				const std::array<std::pair<Vec3, int>, 4> inner{ { { (a + b) * 0.5f, 0b011 }, { (b + c) * 0.5f, 0b110 }, { (c + a) * 0.5f, 0b101 }, { (a + b + c) * (1 / 3.f), 0b111 } } };
				for (const auto& [p, corners] : inner) {
					Guard m;
					if (corners == 0b111) {
						m = look(p);
					} else {
						const auto ends = std::minmax(t[corners == 0b110 ? 1 : 0], t[corners == 0b011 ? 1 : 2]);
						auto [it, fresh] = halfway.try_emplace(ends);
						if (fresh)
							it->second = look(p);
						m = it->second;
					}
					for (int k = 0; k < 3; ++k)
						if (corners >> k & 1) {
							auto& g = guards[t[k]];
							if (m.shares && g.shares && g.rootX == m.rootX && g.rootY == m.rootY)
								g.share = std::max(g.share, m.share);
							if (m.faceRoom >= Guard::Reach)
								continue;
							if (!g.shares && Dot(g.face, m.face) > 0.8f)
								g.faceRoom = std::min(g.faceRoom, m.faceRoom);
							else
								g.leash = std::min(g.leash, m.faceRoom);
						}
				}
			}
		for (std::size_t i = 0; i < guards.size(); ++i) {
			mesh.vertices[i].guard = guards[i].Pack();
			mesh.vertices[i].leash = guards[i].PackLeash();
		}
		return any;
	}
}
