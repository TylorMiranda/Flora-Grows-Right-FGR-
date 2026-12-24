#include "FoliageTrim.h"
#include <algorithm>
#include <bit>
#include <cmath>

namespace ft
{
	// 30 bits: face direction 6+6, face room 5, ground direction 4+4, ground room 5.
	// Stored as a float of size 2 or more. Ordinary meshes only have -1 to 1 in this slot.
	static std::uint32_t Room(float room) { return std::uint32_t(std::sqrt(std::clamp(room / Guard::Reach, 0.f, 1.f)) * 31); }
	static float Room(std::uint32_t code) { return code == 31 ? 1e6f : Guard::Reach * code * code / 961.f; }

	float Guard::Pack() const
	{
		auto grid = [](float x, float range, int top) { return std::uint32_t(std::clamp(std::lround((x / range + 1) * 0.5f * top), 0l, long(top))); };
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

	std::uint8_t Guard::PackLeash() const { return leash >= Reach ? 255 : std::uint8_t(std::max(0.f, leash) / Reach * 254); }

	Guard Guard::Unpack(float packed, std::uint8_t leash)
	{
		Guard g;
		const auto raw = std::bit_cast<std::uint32_t>(packed);
		if (!(std::fabs(packed) >= 2))
			return g;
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
		g.ground = { ((bits >> 17 & 15) / 7.f - 1) * 0.8f, ((bits >> 21 & 15) / 7.f - 1) * 0.8f, 0 };
		g.ground.z = std::sqrt(std::max(0.04f, 1 - Dot(g.ground, g.ground)));
		g.groundRoom = Room(bits >> 25 & 31);
		return g;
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

	bool AddGuards(Mesh& mesh, const Transform& transform, const Obstacles& obstacles)
	{
		const auto& solid = obstacles.Solid();
		bool any = false;
		std::vector<Guard> guards;
		for (const auto& v : mesh.vertices) {
			guards.push_back(Look(transform, solid, transform.Apply(v.pos)));
			any |= guards.back().faceRoom < Guard::Reach;
		}
		// The middle of a leaf must stay clear too, so its corners share what the middle meets
		if (any)
			for (const auto& t : mesh.triangles) {
				const Vec3 a = mesh.vertices[t[0]].pos, b = mesh.vertices[t[1]].pos, c = mesh.vertices[t[2]].pos;
				const std::array<std::pair<Vec3, int>, 4> inner{ { { (a + b) * 0.5f, 0b011 }, { (b + c) * 0.5f, 0b110 }, { (c + a) * 0.5f, 0b101 }, { (a + b + c) * (1 / 3.f), 0b111 } } };
				for (const auto& [p, corners] : inner) {
					const auto m = Look(transform, solid, transform.Apply(p));
					if (m.faceRoom >= Guard::Reach)
						continue;
					for (int k = 0; k < 3; ++k)
						if (corners >> k & 1) {
							auto& g = guards[t[k]];
							if (Dot(g.face, m.face) > 0.8f)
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
