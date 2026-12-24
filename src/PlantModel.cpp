#include "FoliageTrim.h"
#include <algorithm>
#include <limits>
#include <map>
#include <numeric>
#include <queue>
#include <unordered_map>

namespace ft
{
	static constexpr auto None = std::numeric_limits<std::uint32_t>::max();
	static constexpr float Far = 1e30f;

	static Vertex Mix(const Vertex& a, const Vertex& b, float t)
	{
		Vertex r;
		r.pos = a.pos + (b.pos - a.pos) * t;
		r.normal = a.normal + (b.normal - a.normal) * t;
		if (const float l = Length(r.normal); l > 1e-6f)
			r.normal = r.normal * (1 / l);
		r.u = a.u + (b.u - a.u) * t;
		r.v = a.v + (b.v - a.v) * t;
		for (int i = 0; i < 4; ++i)
			r.color[i] = a.color[i] + (b.color[i] - a.color[i]) * t;
		return r;
	}

	struct Cell
	{
		int x, y, z;
		bool operator==(const Cell&) const = default;
	};
	struct CellHash
	{
		std::size_t operator()(const Cell& c) const { return std::size_t(c.x) * 73856093u ^ std::size_t(c.y) * 19349663u ^ std::size_t(c.z) * 83492791u; }
	};
	static Cell CellOf(Vec3 p, float size) { return { int(std::floor(p.x / size)), int(std::floor(p.y / size)), int(std::floor(p.z / size)) }; }

	PlantModel::PlantModel(Mesh a_source, const AlphaMap& alpha, const Settings& a_settings) :
		settings(a_settings), source(std::move(a_source))
	{
		source.alphaTested.resize(source.triangles.size(), 0);
		Subdivide(alpha);
		DropTransparent();
		Connect();
		Measure();
		FindPlants();
		BuildSections();
	}

	static bool Opaque(const AlphaMap& map, float u, float v)
	{
		u -= std::floor(u);
		v -= std::floor(v);
		const int x = std::min(int(u * map.width), map.width - 1), y = std::min(int(v * map.height), map.height - 1);
		return map.texels[std::size_t(y) * map.width + x] >= map.threshold;
	}

	void PlantModel::Subdivide(const AlphaMap& alpha)
	{
		low = { Far, Far, Far };
		high = { -Far, -Far, -Far };
		std::unordered_map<Cell, std::vector<std::uint32_t>, CellHash> weld;
		const float tolerance = 0.01f;
		auto addPoint = [&](Vec3 p) {
			const auto c = CellOf(p, tolerance * 4);
			for (int x = -1; x <= 1; ++x)
				for (int y = -1; y <= 1; ++y)
					for (int z = -1; z <= 1; ++z)
						if (auto it = weld.find({ c.x + x, c.y + y, c.z + z }); it != weld.end())
							for (auto i : it->second)
								if (Length(points[i] - p) < tolerance)
									return i;
			const auto id = std::uint32_t(points.size());
			points.push_back(p);
			weld[c].push_back(id);
			return id;
		};

		// Shared edges must split identically, so the split count is per connected piece
		std::vector<std::uint32_t> corner;
		for (const auto& v : source.vertices)
			corner.push_back(addPoint(v.pos));
		std::vector<std::uint32_t> group(points.size());
		std::iota(group.begin(), group.end(), 0);
		auto find = [&](std::uint32_t i) {
			while (group[i] != i)
				i = group[i] = group[group[i]];
			return i;
		};
		for (const auto& t : source.triangles) {
			group[find(corner[t[1]])] = find(corner[t[0]]);
			group[find(corner[t[2]])] = find(corner[t[0]]);
		}
		std::vector<float> longest(group.size(), 0);
		for (const auto& t : source.triangles)
			for (int i = 0; i < 3; ++i) {
				auto& l = longest[find(corner[t[0]])];
				l = std::max(l, Length(source.vertices[t[i]].pos - source.vertices[t[(i + 1) % 3]].pos));
			}
		points.clear();
		weld.clear();

		for (std::uint32_t s = 0; s < source.triangles.size(); ++s) {
			const auto& t = source.triangles[s];
			const int n = std::clamp(int(std::ceil(longest[find(corner[t[0]])] / settings.detail)), 1, 64);
			const Vertex &a = source.vertices[t[0]], &b = source.vertices[t[1]], &c = source.vertices[t[2]];
			auto at = [&](float i, float j) {  // barycentric position on the split grid
				const float w = i + j;
				return w <= 0 ? a : Mix(a, Mix(b, c, j / w), w / n);
			};
			const bool useAlpha = source.alphaTested[s] && !alpha.texels.empty();
			auto visible = [&](std::array<Vertex, 3>& p) {
				if (!useAlpha)
					return true;
				// Majority of samples: keeps thin blades joined without fusing neighbours
				int hit = 0;
				const Vertex mid = Mix(Mix(p[0], p[1], 0.5f), p[2], 1 / 3.f);
				for (int i = 0; i < 3; ++i) {
					const auto q = Mix(p[i], mid, 0.4f);
					hit += Opaque(alpha, q.u, q.v);
				}
				return hit + 2 * Opaque(alpha, mid.u, mid.v) >= 2;
			};
			std::map<std::pair<int, int>, std::uint32_t> local;
			auto emit = [&](std::array<std::pair<int, int>, 3> g) {
				std::array<Vertex, 3> p;
				for (int i = 0; i < 3; ++i)
					p[i] = at(float(g[i].first), float(g[i].second));
				const bool solid = visible(p);
				Piece piece{ {}, s };
				for (int i = 0; i < 3; ++i) {
					auto [it, fresh] = local.try_emplace(g[i], std::uint32_t(verts.size()));
					if (fresh) {
						verts.push_back(p[i]);
						point.push_back(addPoint(p[i].pos));
					}
					if (solid) {
						low = { std::min(low.x, p[i].pos.x), std::min(low.y, p[i].pos.y), std::min(low.z, p[i].pos.z) };
						high = { std::max(high.x, p[i].pos.x), std::max(high.y, p[i].pos.y), std::max(high.z, p[i].pos.z) };
					}
					piece.v[i] = it->second;
				}
				(solid ? pieces : fringe).push_back(piece);
			};
			for (int i = 0; i < n; ++i)
				for (int j = 0; i + j < n; ++j) {
					emit({ { { i, j }, { i + 1, j }, { i, j + 1 } } });
					if (i + j + 1 < n)
						emit({ { { i + 1, j }, { i + 1, j + 1 }, { i, j + 1 } } });
				}
		}
	}

	// Give ids only to points on visible tissue, and keep just the fringe that touches it
	void PlantModel::DropTransparent()
	{
		std::vector<std::uint32_t> id(points.size(), None);
		std::vector<Vec3> tissue;
		for (const auto& p : pieces)
			for (auto v : p.v)
				if (auto& i = id[point[v]]; i == None) {
					i = std::uint32_t(tissue.size());
					tissue.push_back(points[point[v]]);
				}
		for (auto& p : point)
			p = id[p];
		points = std::move(tissue);
		std::erase_if(fringe, [&](const Piece& p) {
			return std::all_of(p.v.begin(), p.v.end(), [&](auto v) { return point[v] == None; });
		});
	}

	void PlantModel::Connect()
	{
		links.resize(points.size());
		hangingLeaf.assign(points.size(), 0);
		for (const auto& p : pieces)
			for (int i = 0; i < 3; ++i) {
				auto a = point[p.v[i]], b = point[p.v[(i + 1) % 3]];
				if (a != b)
					edges.push_back({ std::min(a, b), std::max(a, b) });
			}
		std::sort(edges.begin(), edges.end());
		std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> open;  // edges with one triangle
		for (std::size_t i = 0; i < edges.size();) {
			auto end = i + 1;
			while (end < edges.size() && edges[end] == edges[i])
				++end;
			if (end - i == 1) {
				open[edges[i][0]].push_back(edges[i][1]);
				open[edges[i][1]].push_back(edges[i][0]);
			}
			i = end;
		}
		edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
		for (auto [a, b] : edges) {
			const float length = Length(points[a] - points[b]);
			links[a].push_back({ b, length });
			links[b].push_back({ a, length });
		}

		// Loose parts (a leaf card floating on a branch) are joined at the nearest point
		part.assign(points.size(), None);
		struct Part { std::vector<std::uint32_t> members; bool rooted{}, card{ true }; };
		std::vector<Part> parts;
		for (std::uint32_t i = 0; i < points.size(); ++i) {
			if (part[i] != None)
				continue;
			const auto id = std::uint32_t(parts.size());
			auto& current = parts.emplace_back();
			current.members.push_back(i);
			part[i] = id;
			for (std::size_t k = 0; k < current.members.size(); ++k) {
				const auto m = current.members[k];
				current.rooted |= points[m].z <= settings.groundHeight;
				for (auto [o, length] : links[m])
					if (part[o] == None) {
						part[o] = id;
						current.members.push_back(o);
					}
			}
		}
		for (const auto& p : pieces)
			if (!source.alphaTested[p.source])
				parts[part[point[p.v[0]]]].card = false;
		if (parts.empty())
			return;
		buried.assign(parts.size(), 0);
		if (std::none_of(parts.begin(), parts.end(), [](const Part& p) { return p.rooted; })) {
			const auto lowest = std::min_element(points.begin(), points.end(), [](Vec3 a, Vec3 b) { return a.z < b.z; }) - points.begin();
			parts[part[lowest]].rooted = true;
		}

		// Prim's algorithm over parts
		std::vector<float> best(points.size(), Far);
		std::vector<std::uint32_t> target(points.size(), None);
		std::vector<std::uint8_t> joined(parts.size(), 0);
		std::vector<std::uint32_t> loose;
		for (std::uint32_t i = 0; i < points.size(); ++i)
			if (!parts[part[i]].rooted)
				loose.push_back(i);
		auto join = [&](const Part& p) {
			for (auto l : loose)
				if (!joined[part[l]])
					for (auto m : p.members)
						if (const float d = Length(points[l] - points[m]); d < best[l]) {
							best[l] = d;
							target[l] = m;
						}
		};
		for (std::size_t i = 0; i < parts.size(); ++i)
			joined[i] = parts[i].rooted;
		if (!loose.empty())
			for (const auto& p : parts)
				if (p.rooted)
					join(p);
		while (true) {
			std::uint32_t pick = None;
			for (auto l : loose)
				if (!joined[part[l]] && (pick == None || best[l] < best[pick]))
					pick = l;
			if (pick == None)
				break;
			const auto& p = parts[part[pick]];
			auto bridge = [&](std::uint32_t from) {
				links[from].push_back({ target[pick], best[pick] });
				links[target[pick]].push_back({ from, best[pick] });
			};
			// Branches are usually open tubes pushed into their parent. Measuring from the
			// whole base ring keeps later cuts square to the branch.
			std::vector<std::uint32_t> ring;
			float gap = Far;
			if (!p.card)
				for (auto m : p.members)
					if (open.contains(m))
						if (const float d = Length(points[m] - points[pick]); d < gap) {
							gap = d;
							ring.assign(1, m);
						}
			if (!ring.empty()) {
				std::unordered_map<std::uint32_t, bool> seen{ { ring[0], true } };
				float width = 0;
				for (std::size_t k = 0; k < ring.size(); ++k) {
					width = std::max(width, Length(points[ring[k]] - points[ring[0]]));
					for (auto o : open[ring[k]])
						if (seen.try_emplace(o, true).second)
							ring.push_back(o);
				}
				if (gap > width * 3)
					ring.clear();
			}
			if (ring.empty())
				bridge(pick);
			else
				buried[part[pick]] = gap;
			for (auto r : ring)
				bridge(r);
			joined[part[pick]] = 1;
			if (p.card)
				for (auto m : p.members)
					hangingLeaf[m] = 1;
			join(p);
		}
	}

	void PlantModel::Measure()
	{
		distance.assign(points.size(), Far);
		previous.assign(points.size(), None);
		using Entry = std::pair<float, std::uint32_t>;
		std::priority_queue<Entry, std::vector<Entry>, std::greater<>> open;
		float bottom = Far;
		for (auto p : points)
			bottom = std::min(bottom, p.z);
		const float ground = std::max(settings.groundHeight, bottom + 0.01f);
		for (std::uint32_t i = 0; i < points.size(); ++i)
			if (points[i].z <= ground && !hangingLeaf[i]) {
				distance[i] = 0;
				open.push({ 0.f, i });
			}
		while (!open.empty()) {
			const auto [d, i] = open.top();
			open.pop();
			if (d > distance[i])
				continue;
			for (auto [o, length] : links[i])
				if (const float next = d + length; next < distance[o]) {
					distance[o] = next;
					previous[o] = i;
					open.push({ next, o });
				}
		}
	}

	// One mesh can hold several plants. Roots that touch or nearly touch are one plant,
	// and everything else belongs to the plant it grows from.
	void PlantModel::FindPlants()
	{
		constexpr float Reach = 3;
		std::vector<std::uint32_t> group(points.size());
		std::iota(group.begin(), group.end(), 0);
		auto find = [&](std::uint32_t i) {
			while (group[i] != i)
				i = group[i] = group[group[i]];
			return i;
		};
		std::unordered_map<Cell, std::vector<std::uint32_t>, CellHash> near;
		std::unordered_map<std::uint32_t, std::uint32_t> rootOfPart;
		for (std::uint32_t i = 0; i < points.size(); ++i) {
			if (previous[i] != None) {
				group[find(i)] = find(previous[i]);
				continue;
			}
			if (auto [it, fresh] = rootOfPart.try_emplace(part[i], i); !fresh)
				group[find(i)] = find(it->second);
			const auto c = CellOf(points[i], Reach);
			for (int x = -1; x <= 1; ++x)
				for (int y = -1; y <= 1; ++y)
					for (int z = -1; z <= 1; ++z)
						if (auto it = near.find({ c.x + x, c.y + y, c.z + z }); it != near.end())
							for (auto o : it->second)
								if (Length(points[o] - points[i]) <= Reach)
									group[find(i)] = find(o);
			near[c].push_back(i);
		}
		std::unordered_map<std::uint32_t, std::uint32_t> id;
		plant.resize(points.size());
		for (std::uint32_t i = 0; i < points.size(); ++i)
			plant[i] = id.try_emplace(find(i), std::uint32_t(id.size())).first->second;
		plantCount = std::uint32_t(id.size());
	}

	// Slice the plant into bands of equal distance from the ground. Each connected
	// patch in a band is one section, and sections form a tree that follows the stems.
	void PlantModel::BuildSections()
	{
		const float band = settings.detail * 2;
		section.assign(points.size(), None);
		auto bandOf = [&](std::uint32_t i) { return int(distance[i] / band); };
		std::vector<std::uint32_t> order(points.size()), stack;
		std::iota(order.begin(), order.end(), 0);
		std::sort(order.begin(), order.end(), [&](auto a, auto b) { return distance[a] < distance[b]; });
		for (auto first : order) {
			if (section[first] != None)
				continue;
			const auto id = std::uint32_t(sections.size());
			auto& s = sections.emplace_back();
			s.leaf = hangingLeaf[first];
			s.entry = first;
			stack.assign(1, first);
			section[first] = id;
			while (!stack.empty()) {
				const auto i = stack.back();
				stack.pop_back();
				s.start = std::min(s.start, distance[i]);
				s.end = std::max(s.end, distance[i]);
				s.low = std::min(s.low, points[i].z);
				for (auto [o, length] : links[i])
					if (section[o] == None && part[o] == part[i] && bandOf(o) == bandOf(i)) {
						section[o] = id;
						stack.push_back(o);
					}
			}
		}
		for (std::uint32_t id = 0; id < sections.size(); ++id)
			if (const auto from = previous[sections[id].entry]; from != None) {
				sections[id].parent = std::int32_t(section[from]);
				if (part[from] != part[sections[id].entry])
					sections[id].buried = buried[part[sections[id].entry]];
				sections[section[from]].children.push_back(id);
			}
		for (auto id = std::int32_t(sections.size()) - 1; id >= 0; --id) {  // children always follow parents
			auto& s = sections[id];
			s.reach = std::max(s.reach, s.end);
			if (s.parent >= 0)
				sections[s.parent].reach = std::max(sections[s.parent].reach, s.reach);
			// A crown is the base several shoots share. Contact there must not take them all.
			if (s.parent < 0 || (settings.kind == Kind::Herbaceous && s.low <= settings.crownHeight))
				s.crown = std::count_if(s.children.begin(), s.children.end(), [&](auto c) {
					return (s.leaf || !sections[c].leaf) && sections[c].reach - s.end >= settings.minBranch;
				}) > 1;
		}
	}

	float PlantModel::Bend::AngleAt(Vec3 p) const
	{
		return angle * std::clamp(Dot(p - base, along) / length, 0.f, 1.f);
	}

	Vec3 PlantModel::Bend::Turn(Vec3 v, float a) const
	{
		const float x = Dot(v, along), y = Dot(v, toward);
		return v + along * (x * (std::cos(a) - 1) - y * std::sin(a)) + toward * (x * std::sin(a) + y * (std::cos(a) - 1));
	}

	Vec3 PlantModel::Bend::Apply(Vec3 p) const
	{
		const float a = Dot(p - base, along);
		if (a <= 0 || angle <= 0)
			return p;
		const float phi = AngleAt(p), radius = length / angle, past = std::max(0.f, a - length);
		const Vec3 centre = base + along * (radius * std::sin(phi) + past * std::cos(phi)) + toward * (radius * (1 - std::cos(phi)) + past * std::sin(phi));
		return centre + Turn(p - base - along * a, phi);
	}

	bool PlantModel::FindBend(std::uint32_t top, const std::vector<std::uint8_t>& member, const Transform& transform, const Obstacles& obstacles, Bend& bend) const
	{
		std::vector<std::uint32_t> mine;
		std::vector<std::array<std::uint32_t, 2>> spans;
		Vec3 tip;
		std::size_t tips = 0, feet = 0;
		bend.base = {};
		for (std::uint32_t i = 0; i < points.size(); ++i) {
			if (!member[section[i]])
				continue;
			mine.push_back(i);
			if (distance[i] <= sections[top].start + settings.detail) {
				bend.base = bend.base + points[i];
				++feet;
			}
			if (distance[i] >= sections[top].reach - settings.detail * 2) {
				tip = tip + points[i];
				++tips;
			}
		}
		if (mine.empty() || !feet || !tips)
			return false;
		bend.base = bend.base * (1.f / feet);
		bend.along = tip * (1.f / tips) - bend.base;
		bend.length = Length(bend.along);
		if (bend.length < settings.detail)
			return false;
		bend.along = bend.along * (1 / bend.length);
		for (auto e : edges)
			if (member[section[e[0]]] || member[section[e[1]]])
				spans.push_back(e);

		std::vector<std::uint32_t> faces;
		for (std::uint32_t k = 0; k < pieces.size(); ++k)
			if (std::any_of(pieces[k].v.begin(), pieces[k].v.end(), [&](auto v) { return member[section[point[v]]]; }))
				faces.push_back(k);
		std::vector<std::uint8_t> inside(points.size(), 0);
		for (auto i : mine)
			inside[i] = 1;
		std::vector<Vec3> placed(points.size());
		for (auto e : spans)
			for (auto i : e)
				if (!inside[i])
					placed[i] = transform.Apply(points[i]);
		auto clear = [&] {
			for (auto i : mine) {
				const Vec3 p = bend.Apply(points[i]);
				if (p.z < std::min(points[i].z, 0.f) - 0.01f)  // do not push it into the ground instead
					return false;
				placed[i] = transform.Apply(p);
			}
			for (auto e : spans)
				if (obstacles.HitsSegment(placed[e[0]], placed[e[1]]))
					return false;
			for (auto k : faces)
				if (obstacles.Pierces(placed[point[pieces[k].v[0]]], placed[point[pieces[k].v[1]]], placed[point[pieces[k].v[2]]]))
					return false;
			return std::none_of(mine.begin(), mine.end(), [&](auto i) { return obstacles.Contains(placed[i]); });
		};

		Vec3 side = Cross(bend.along, std::fabs(bend.along.z) < 0.9f ? Vec3{ 0, 0, 1 } : Vec3{ 1, 0, 0 });
		side = side * (1 / Length(side));
		const Vec3 other = Cross(bend.along, side);
		constexpr float Degree = 3.14159265f / 180;
		constexpr int Directions = 12;
		for (float a = 10; a <= settings.maxBend; a += 10)  // smallest bend that works, any direction
			for (int d = 0; d < Directions; ++d) {
				const float w = d * 2 * 3.14159265f / Directions;
				bend.toward = side * std::cos(w) + other * std::sin(w);
				bend.angle = a * Degree;
				if (clear())
					return true;
			}
		return false;
	}

	Result PlantModel::Trim(const Transform& transform, const Obstacles& obstacles) const
	{
		Result result;
		if (pieces.empty())
			return result;

		Vec3 wl{ Far, Far, Far }, wh{ -Far, -Far, -Far };
		for (int i = 0; i < 8; ++i) {
			const auto p = transform.Apply({ i & 1 ? high.x : low.x, i & 2 ? high.y : low.y, i & 4 ? high.z : low.z });
			wl = { std::min(wl.x, p.x), std::min(wl.y, p.y), std::min(wl.z, p.z) };
			wh = { std::max(wh.x, p.x), std::max(wh.y, p.y), std::max(wh.z, p.z) };
		}
		if (!obstacles.Overlaps(wl, wh))
			return result;

		std::vector<Vec3> world(points.size());
		std::vector<std::uint8_t> clipped(sections.size(), 0);
		std::vector<float> clipStart(sections.size(), Far);  // last clean distance before the contact
		std::vector<std::uint8_t> lost(points.size(), 0);  // crown tissue that clips
		bool any = false;
		for (std::size_t i = 0; i < points.size(); ++i)
			world[i] = transform.Apply(points[i]);

		// Plants do not grow inside things: a base in an object removes the whole plant
		std::vector<std::uint8_t> doomed(plantCount, 0);
		for (std::size_t i = 0; i < points.size(); ++i)
			if (previous[i] == None && !doomed[plant[i]] && obstacles.Contains(world[i]))
				doomed[plant[i]] = 1;
		for (auto [a, b] : edges)
			if (previous[a] == None && previous[b] == None && !doomed[plant[a]] && obstacles.HitsSegment(world[a], world[b]))
				doomed[plant[a]] = 1;
		result.plantsRemoved = int(std::count(doomed.begin(), doomed.end(), 1));
		any = result.plantsRemoved > 0;

		for (std::size_t i = 0; i < points.size(); ++i) {
			if (doomed[plant[i]]) {
				lost[i] = 1;
				continue;
			}
			if (sections[section[i]].crown) {
				if (obstacles.Contains(world[i]))
					any = lost[i] = 1;
				continue;
			}
			if (distance[i] < clipStart[section[i]] && obstacles.Contains(world[i])) {
				any = clipped[section[i]] = 1;
				clipStart[section[i]] = distance[i];
			}
		}
		auto contact = [&](std::uint32_t outer, float inner) {  // blame the far end, not the stem behind it
			if (doomed[plant[outer]])
				return;
			any = true;
			const auto in = section[outer];
			if (sections[in].crown)
				lost[outer] = 1;
			else {
				clipped[in] = 1;
				clipStart[in] = std::min(clipStart[in], inner);
			}
		};
		for (auto [a, b] : edges)
			if (obstacles.HitsSegment(world[a], world[b]))
				contact(distance[a] > distance[b] ? a : b, std::min(distance[a], distance[b]));
		for (const auto& p : pieces) {
			std::array<std::uint32_t, 3> t{ point[p.v[0]], point[p.v[1]], point[p.v[2]] };
			if (obstacles.Pierces(world[t[0]], world[t[1]], world[t[2]])) {
				std::sort(t.begin(), t.end(), [&](auto a, auto b) { return distance[a] < distance[b]; });
				contact(t[2], distance[t[0]]);
			}
		}
		if (!any)
			return result;

		// Trace each clipping section back to where its stem or branch begins
		std::vector<float> cutAt(sections.size(), Far);
		std::vector<std::uint8_t> traced(sections.size(), 0);
		for (std::uint32_t id = 0; id < sections.size(); ++id) {
			if (!clipped[id])
				continue;
			auto top = id;
			while (sections[top].parent >= 0) {
				const auto& parent = sections[sections[top].parent];
				if (settings.kind == Kind::Woody && sections[top].leaf && !parent.leaf)
					break;  // a leaf comes off at its joint
				const bool fork = std::any_of(parent.children.begin(), parent.children.end(), [&](auto c) {
					return c != top && (sections[top].leaf || !sections[c].leaf) && sections[c].reach - parent.end >= settings.minBranch;
				});
				const bool own = sections[top].reach - parent.end >= settings.minBranch;
				if (fork && own && (settings.kind == Kind::Woody || parent.low <= settings.crownHeight))
					break;
				top = std::uint32_t(sections[top].parent);
			}
			// The stub must end before the part that clips
			const float stub = settings.kind == Kind::Woody ? settings.nubLength + sections[top].buried : 0;
			cutAt[top] = std::min({ cutAt[top], sections[top].start + stub, clipStart[id] });
			traced[top] = 1;
		}
		for (std::uint32_t id = 0; id < sections.size(); ++id)  // shoots standing on lost crown tissue
			if (const auto from = previous[sections[id].entry]; from != None && lost[from] && !doomed[plant[from]]) {
				cutAt[id] = 0;
				traced[id] = 1;
			}
		std::vector<Bend> bends;
		std::vector<std::uint32_t> bendOf(sections.size(), None);
		std::vector<std::uint8_t> settled(sections.size(), 0);
		if (settings.bend)
			for (std::uint32_t id = 0; id < sections.size(); ++id) {
				const auto parent = sections[id].parent;
				if (parent >= 0 && settled[parent]) {
					settled[id] = 1;
					continue;
				}
				if (!traced[id])
					continue;
				settled[id] = 1;
				const auto from = previous[sections[id].entry];
				if (from != None && lost[from])
					continue;  // its base is inside the object
				std::vector<std::uint8_t> member(sections.size(), 0);
				member[id] = 1;
				for (auto c = id + 1; c < sections.size(); ++c)
					member[c] = sections[c].parent >= 0 && member[sections[c].parent];
				Bend bend;
				if (!FindBend(id, member, transform, obstacles, bend))
					continue;
				for (std::uint32_t c = id; c < sections.size(); ++c)
					if (member[c]) {
						bendOf[c] = std::uint32_t(bends.size());
						cutAt[c] = Far;
						traced[c] = 0;
					}
				bends.push_back(bend);
			}
		result.bent = int(bends.size());
		for (std::uint32_t id = 0; id < sections.size(); ++id) {  // everything past a cut goes with it
			const auto parent = sections[id].parent;
			if (parent >= 0 && cutAt[parent] != Far)
				cutAt[id] = std::min(cutAt[id], cutAt[parent]);
			else if (traced[id])
				++(settings.kind == Kind::Woody && sections[id].leaf ? result.leavesRemoved : result.sectionsRemoved);
		}

		auto keep = [&](std::uint32_t p) {  // positive = stays, magnitude = distance to the cut
			if (lost[p])
				return -Far;
			const float cut = cutAt[section[p]];
			if (cut == Far)
				return Far;
			if (hangingLeaf[p] || settings.kind == Kind::Herbaceous)
				return -Far;
			return cut - distance[p];
		};

		std::vector<std::uint8_t> touched(source.triangles.size(), 0);
		bool survivors = false;
		for (const auto& p : pieces)
			for (auto v : p.v) {
				const bool stays = keep(point[v]) > 0;
				survivors |= stays;
				if (!stays || bendOf[section[point[v]]] != None)
					touched[p.source] = 1;
			}
		if (!survivors) {
			result.state = Result::State::Removed;
			return result;
		}

		auto& out = result.mesh;
		std::vector<std::uint32_t> remap(verts.size(), None), remapSource(source.vertices.size(), None);
		auto useSource = [&](std::uint32_t v) {
			if (remapSource[v] == None) {
				remapSource[v] = std::uint32_t(out.vertices.size());
				out.vertices.push_back(source.vertices[v]);
			}
			return remapSource[v];
		};
		auto shaped = [&](std::uint32_t v, std::uint32_t with) {
			auto r = verts[v];
			if (with != None) {
				const auto& b = bends[with];
				r.normal = b.Turn(r.normal, b.AngleAt(r.pos));
				r.pos = b.Apply(r.pos);
				r.color[3] *= settings.bentWind;
			}
			return r;
		};
		auto use = [&](std::uint32_t v) {
			if (remap[v] == None) {
				remap[v] = std::uint32_t(out.vertices.size());
				out.vertices.push_back(shaped(v, bendOf[section[point[v]]]));
			}
			return remap[v];
		};
		auto addTriangle = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint8_t card) {
			out.triangles.push_back({ a, b, c });
			out.alphaTested.push_back(card);
		};
		for (std::uint32_t s = 0; s < source.triangles.size(); ++s)  // untouched triangles stay as authored
			if (!touched[s]) {
				const auto& t = source.triangles[s];
				addTriangle(useSource(t[0]), useSource(t[1]), useSource(t[2]), source.alphaTested[s]);
			}

		// Cut points keyed by welded edge so the rim chains across UV seams
		using Key = std::pair<std::uint32_t, std::uint32_t>;
		std::map<Key, Key> rim;
		std::map<Key, Vertex> rimVertex;
		for (const auto& p : pieces) {
			if (!touched[p.source])
				continue;
			const auto card = source.alphaTested[p.source];
			std::array<float, 3> k;
			int kept = 0;
			bool hard = false;
			for (int i = 0; i < 3; ++i) {
				k[i] = keep(point[p.v[i]]);
				kept += k[i] > 0;
				hard |= k[i] == -Far;
			}
			if (kept == 3) {
				addTriangle(use(p.v[0]), use(p.v[1]), use(p.v[2]), card);
				continue;
			}
			if (kept == 0 || hard)
				continue;
			std::array<std::uint32_t, 4> poly;
			int count = 0;
			Key leave{}, enter{};
			for (int i = 0; i < 3; ++i) {
				const int j = (i + 1) % 3;
				if (k[i] > 0)
					poly[count++] = use(p.v[i]);
				if ((k[i] > 0) == (k[j] > 0))
					continue;
				const int in = k[i] > 0 ? i : j, gone = k[i] > 0 ? j : i;
				const float room = k[in] == Far ? distance[point[p.v[gone]]] - distance[point[p.v[in]]] + k[gone] : k[in];
				const float t = std::clamp(room / std::max(1e-6f, room - k[gone]), 0.f, 1.f);
				const auto v = Mix(verts[p.v[in]], verts[p.v[gone]], t);
				const Key key = std::minmax(point[p.v[i]], point[p.v[j]]);
				poly[count++] = std::uint32_t(out.vertices.size());
				out.vertices.push_back(v);
				rimVertex.try_emplace(key, v);
				(k[i] > 0 ? leave : enter) = key;
			}
			addTriangle(poly[0], poly[1], poly[2], card);
			if (count == 4)
				addTriangle(poly[0], poly[2], poly[3], card);
			if (!card)
				rim[enter] = leave;
		}

		std::map<std::pair<std::uint32_t, std::uint32_t>, std::uint32_t> soft;
		for (const auto& p : fringe) {  // soft edges of the blades that stay; they follow the blade they border
			if (!touched[p.source])
				continue;
			std::uint32_t with = None;
			bool stays = true;
			for (auto v : p.v)
				if (point[v] != None) {
					stays &= keep(point[v]) > 0;
					if (with == None)
						with = bendOf[section[point[v]]];
				}
			if (!stays)
				continue;
			std::array<Vec3, 3> w;
			for (int i = 0; i < 3; ++i)
				w[i] = transform.Apply(shaped(p.v[i], with).pos);
			if (obstacles.HitsSegment(w[0], w[1]) || obstacles.HitsSegment(w[1], w[2]) || obstacles.HitsSegment(w[2], w[0]) || obstacles.Pierces(w[0], w[1], w[2]) || obstacles.Contains(w[0]))
				continue;
			std::array<std::uint32_t, 3> t;
			for (int i = 0; i < 3; ++i) {
				if (point[p.v[i]] != None) {
					t[i] = use(p.v[i]);
					continue;
				}
				auto [it, fresh] = soft.try_emplace({ p.v[i], with }, std::uint32_t(out.vertices.size()));
				if (fresh)
					out.vertices.push_back(shaped(p.v[i], with));
				t[i] = it->second;
			}
			addTriangle(t[0], t[1], t[2], 1);
		}

		while (!rim.empty()) {  // close cut branches; open sheets have no loop to close
			std::vector<Key> loop;
			const Key start = rim.begin()->first;
			Key at = start;
			while (true) {
				const auto it = rim.find(at);
				if (it == rim.end())
					break;
				loop.push_back(at);
				at = it->second;
				rim.erase(it);
			}
			if (at != start || loop.size() < 3)
				continue;
			Vertex centre = rimVertex[loop[0]];
			Vec3 sum;
			for (const auto& q : loop)
				sum = sum + rimVertex[q].pos;
			centre.pos = sum * (1.f / loop.size());
			Vec3 facing;
			for (std::size_t i = 0; i < loop.size(); ++i)
				facing = facing + Cross(rimVertex[loop[i]].pos - centre.pos, rimVertex[loop[(i + 1) % loop.size()]].pos - centre.pos);
			if (const float l = Length(facing); l > 1e-9f)
				facing = facing * (1 / l);
			centre.normal = facing;
			const auto base = std::uint32_t(out.vertices.size());
			out.vertices.push_back(centre);
			for (const auto& q : loop) {
				auto v = rimVertex[q];
				v.normal = facing;
				out.vertices.push_back(v);
			}
			for (std::uint32_t i = 0; i < loop.size(); ++i)
				addTriangle(base, base + 1 + i, base + 1 + (i + 1) % std::uint32_t(loop.size()), 0);
			++result.nubs;
		}
		result.state = out.triangles.empty() ? Result::State::Removed : Result::State::Changed;
		return result;
	}
}
