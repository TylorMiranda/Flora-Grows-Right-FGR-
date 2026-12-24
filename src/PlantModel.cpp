#include <optional>
#include <set>
#include "FoliageTrim.h"
#include <algorithm>
#include <limits>
#include <map>
#include <numeric>
#include <queue>
#include <tuple>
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
		r.tangent = a.tangent + (b.tangent - a.tangent) * t;
		r.bitangent = a.bitangent + (b.bitangent - a.bitangent) * t;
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

	PlantModel::PlantModel(Mesh a_source, const std::vector<AlphaMap>& a_alphas, const Settings& a_settings) :
		settings(a_settings), source(std::move(a_source)), alphas(a_alphas)
	{
		source.alphaTested.resize(source.triangles.size(), 0);
		source.shape.resize(source.triangles.size(), 0);
		for (auto& a : alphas)
			a.Index();
		Subdivide(alphas);
		DropTransparent();
		Connect();
		Measure();
		FindPlants();
		BuildSections();
		native = Meetings(points, nullptr);
	}

	bool AlphaMap::Opaque(float u, float v) const
	{
		u -= std::floor(u);
		v -= std::floor(v);
		const int x = std::min(int(u * width), width - 1), y = std::min(int(v * height), height - 1);
		return texels[std::size_t(y) * width + x] >= threshold;
	}

	bool AlphaMap::Touches(const std::array<std::array<float, 2>, 3>& uv) const
	{
		float x[3], y[3];
		for (int i = 0; i < 3; ++i) {
			x[i] = uv[i][0] * width;
			y[i] = uv[i][1] * height;
		}
		const float area = (x[1] - x[0]) * (y[2] - y[0]) - (x[2] - x[0]) * (y[1] - y[0]);
		const float turn = area < 0 ? -1.f : 1.f;
		const int x0 = int(std::floor(std::min({ x[0], x[1], x[2] }))), x1 = int(std::floor(std::max({ x[0], x[1], x[2] })));
		const int y0 = int(std::floor(std::min({ y[0], y[1], y[2] }))), y1 = int(std::floor(std::max({ y[0], y[1], y[2] })));
		auto wrap = [](int v, int n) { return ((v % n) + n) % n; };
		if (!below.empty() && x1 - x0 < width && y1 - y0 < height) {
			const int a = wrap(x0, width), b = a + x1 - x0, c = wrap(y0, height), d = c + y1 - y0;
			if (b < width && d < height) {
				auto count = [&](int i, int j) { return below[std::size_t(j) * (width + 1) + i]; };
				if (count(b + 1, d + 1) - count(a, d + 1) - count(b + 1, c) + count(a, c) == 0)
					return false;
			}
		}
		if (Opaque((uv[0][0] + uv[1][0] + uv[2][0]) / 3, (uv[0][1] + uv[1][1] + uv[2][1]) / 3))
			return true;
		for (int j = y0; j <= y1; ++j) {
			// Only the stretch of this row that the triangle covers, and only if anything is there
			float left = 1e30f, right = -1e30f;
			for (int k = 0; k < 3; ++k) {
				const int m = (k + 1) % 3;
				const float top = std::max(std::min(y[k], y[m]), float(j)), end = std::min(std::max(y[k], y[m]), float(j + 1));
				if (top > end)
					continue;
				const float slope = y[m] != y[k] ? (x[m] - x[k]) / (y[m] - y[k]) : 0;
				for (float q : { top, end }) {
					const float at = y[m] != y[k] ? x[k] + (q - y[k]) * slope : x[k];
					left = std::min(left, at);
					right = std::max(right, at);
				}
				if (y[m] == y[k]) {
					left = std::min({ left, x[k], x[m] });
					right = std::max({ right, x[k], x[m] });
				}
			}
			const int from = std::max(x0, int(std::floor(left)) - 1), to = std::min(x1, int(std::floor(right)) + 1);
			if (from > to)
				continue;
			if (const int a = wrap(from, width), b = a + to - from, c = wrap(j, height); !below.empty() && b < width) {
				auto count = [&](int i, int row) { return below[std::size_t(row) * (width + 1) + i]; };
				if (count(b + 1, c + 1) - count(a, c + 1) - count(b + 1, c) + count(a, c) == 0)
					continue;
			}
			for (int i = from; i <= to; ++i) {
				if (texels[std::size_t(wrap(j, height)) * width + wrap(i, width)] < threshold)
					continue;
				bool out = false;
				for (int k = 0; k < 3 && !out; ++k) {  // texel square against each edge
					const int m = (k + 1) % 3;
					const float ex = (x[m] - x[k]) * turn, ey = (y[m] - y[k]) * turn;
					const float px = i + (ey < 0 ? 1.f : 0.f), py = j + (ex > 0 ? 1.f : 0.f);
					out = ex * (py - y[k]) - ey * (px - x[k]) < 0;
				}
				if (!out)
					return true;
			}
		}
		return false;
	}

	void AlphaMap::Index()
	{
		if (texels.empty() || !below.empty())
			return;
		below.assign(std::size_t(width + 1) * (height + 1), 0);
		for (int y = 0; y < height; ++y)
			for (std::uint32_t x = 0, row = 0; x < std::uint32_t(width); ++x) {
				row += texels[std::size_t(y) * width + x] >= threshold;
				below[std::size_t(y + 1) * (width + 1) + x + 1] = below[std::size_t(y) * (width + 1) + x + 1] + row;
			}
	}

	void PlantModel::Subdivide(const std::vector<AlphaMap>& alphas)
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
			// A power of two, so clean areas can be merged back into large triangles
			const float wanted = longest[find(corner[t[0]])] / settings.detail;
			int n = 1;
			while (n < 64 && float(n) * 1.42f < wanted)
				n *= 2;
			const Vertex &a = source.vertices[t[0]], &b = source.vertices[t[1]], &c = source.vertices[t[2]];
			const auto* alpha = source.alphaTested[s] && source.shape[s] < alphas.size() && !alphas[source.shape[s]].texels.empty() ? &alphas[source.shape[s]] : nullptr;
			grids.push_back({ std::uint32_t(verts.size()), n });
			for (int i = 0; i <= n; ++i)
				for (int j = 0; i + j <= n; ++j) {
					const int w = i + j;
					verts.push_back(w == 0 ? a : Mix(a, Mix(b, c, float(j) / w), float(w) / n));
					point.push_back(addPoint(verts.back().pos));
				}
			// Percent of a piece that is visible. Thin stems need close sampling to be seen at all.
			auto coverage = [&](const std::array<std::uint32_t, 3>& v) {
				if (!alpha)
					return 100;
				constexpr int Steps = 7;
				int hit = 0, all = 0;
				for (int i = 0; i < Steps; ++i)
					for (int j = 0; i + j < Steps; ++j, ++all) {
						const float x = (i + 0.33f) / Steps, y = (j + 0.33f) / Steps, z = 1 - x - y;
						hit += alpha->Opaque(verts[v[0]].u * z + verts[v[1]].u * x + verts[v[2]].u * y, verts[v[0]].v * z + verts[v[1]].v * x + verts[v[2]].v * y);
					}
				return hit * 100 / all;
			};
			auto emit = [&](std::array<std::uint32_t, 3> v, std::uint32_t cell) {
				const int seen = coverage(v);
				if (!seen && !alpha->Touches({ { { verts[v[0]].u, verts[v[0]].v }, { verts[v[1]].u, verts[v[1]].v }, { verts[v[2]].u, verts[v[2]].v } } }))
					return;
				(seen >= 25 ? pieces : fringe).push_back({ v, s, cell });
				for (auto i : v) {
					const auto p = verts[i].pos;
					low = { std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z) };
					high = { std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z) };
				}
			};
			const auto g = grids.back();
			for (int i = 0; i < n; ++i)
				for (int j = 0; i + j < n; ++j) {
					const auto cell = std::uint32_t(i * n + j) * 2;
					emit({ g.At(i, j), g.At(i + 1, j), g.At(i, j + 1) }, cell);
					if (i + j + 1 < n)
						emit({ g.At(i + 1, j), g.At(i + 1, j + 1), g.At(i, j + 1) }, cell + 1);
				}
		}
	}

	// Give ids only to points on visible tissue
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
		floating.assign(parts.size(), 0);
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
		std::vector<std::uint8_t> hanging(parts.size(), 0), carries(parts.size(), 0);
		while (true) {
			std::uint32_t pick = None;
			for (auto l : loose)
				if (!joined[part[l]] && (pick == None || best[l] < best[pick]))
					pick = l;
			if (pick == None)
				break;
			const auto& p = parts[part[pick]];
			floating[part[pick]] = best[pick] > std::max(6.f, settings.detail * 3);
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
			hanging[part[pick]] = p.card;
			if (!floating[part[pick]])
				carries[part[target[pick]]] = 1;
			join(p);
		}
		for (std::uint32_t i = 0; i < points.size(); ++i)  // a card holding up other parts is a stem
			hangingLeaf[i] = hanging[part[i]] && !carries[part[i]];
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
		auto spread = [&] {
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
		};
		spread();
		if (settings.kind == Kind::Woody)
			return;
		// Ground cover is often a mat of low cards that never touch the ground in the mesh.
		// It roots as it creeps, so a separate low piece far from any root gets its own.
		float top = -Far;
		for (auto p : points)
			top = std::max(top, p.z);
		std::vector<float> entry(floating.size(), Far), low(floating.size(), Far);
		for (std::uint32_t i = 0; i < points.size(); ++i) {
			entry[part[i]] = std::min(entry[part[i]], distance[i]);
			low[part[i]] = std::min(low[part[i]], points[i].z);
		}
		for (std::uint32_t i = 0; i < points.size(); ++i) {
			const auto p = part[i];
			if (!hangingLeaf[i] && low[p] <= bottom + (top - bottom) * 0.35f && entry[p] > (low[p] - bottom) * 2 + 12 && points[i].z <= low[p] + settings.groundHeight) {
				distance[i] = 0;
				previous[i] = None;
				open.push({ 0.f, i });
			}
		}
		spread();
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
		feet.assign(plantCount, {});
		lowest.assign(plantCount, { Far, Far, Far });
		highest.assign(plantCount, { -Far, -Far, -Far });
		for (std::uint32_t i = 0; i < points.size(); ++i) {
			auto &l = lowest[plant[i]], &h = highest[plant[i]];
			const auto p = points[i];
			l = { std::min(l.x, p.x - settings.detail), std::min(l.y, p.y - settings.detail), std::min(l.z, p.z - settings.detail) };
			h = { std::max(h.x, p.x + settings.detail), std::max(h.y, p.y + settings.detail), std::max(h.z, p.z + settings.detail) };
		}
		std::vector<float> count(plantCount, 0);
		for (std::uint32_t i = 0; i < points.size(); ++i)
			if (previous[i] == None) {
				feet[plant[i]] = feet[plant[i]] + points[i];
				++count[plant[i]];
			}
		for (std::uint32_t k = 0; k < plantCount; ++k) {
			feet[k] = feet[k] * (1 / count[k]);
			feet[k].z = 0;  // the level the mesh was made to stand at
		}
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
				if (const auto own = part[sections[id].entry]; part[from] != own) {
					sections[id].buried = buried[own];
					sections[id].loose = floating[own];
				}
				sections[section[from]].children.push_back(id);
			}
		onward.assign(points.size(), None);
		std::vector<std::vector<std::uint32_t>> within(sections.size());
		for (std::uint32_t i = 0; i < points.size(); ++i)
			within[section[i]].push_back(i);
		for (std::uint32_t id = 0; id < sections.size(); ++id)
			for (auto i : within[id]) {
				float best = Far;
				for (auto c : sections[id].children)
					if (const float d = Length(points[sections[c].entry] - points[i]); part[sections[c].entry] == part[i] && d < best) {
						best = d;
						onward[i] = c;
					}
			}
		for (auto id = std::int32_t(sections.size()) - 1; id >= 0; --id) {  // children always follow parents
			auto& s = sections[id];
			s.reach = std::max(s.reach, s.end);
			if (s.parent >= 0 && !s.loose)
				sections[s.parent].reach = std::max(sections[s.parent].reach, s.reach);
			// A crown is the base several shoots share. Contact there must not take them all.
			if (s.parent < 0 || (settings.kind == Kind::Herbaceous && s.low <= settings.crownHeight))
				s.crown = std::count_if(s.children.begin(), s.children.end(), [&](auto c) {
					return !sections[c].loose && (s.leaf || !sections[c].leaf) && sections[c].reach - s.end >= settings.minBranch;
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
		float reach = 0;
		for (std::uint32_t c = top; c < sections.size(); ++c)
			if (member[c])
				reach = std::max(reach, sections[c].end);
		for (std::uint32_t i = 0; i < points.size(); ++i) {
			if (!member[section[i]])
				continue;
			mine.push_back(i);
			if (distance[i] <= sections[top].start + settings.detail) {
				bend.base = bend.base + points[i];
				++feet;
			}
			if (distance[i] >= reach - settings.detail * 2) {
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

	using Matrix = std::array<Vec3, 3>;  // rows
	static constexpr Matrix Same{ Vec3{ 1, 0, 0 }, Vec3{ 0, 1, 0 }, Vec3{ 0, 0, 1 } };
	static Vec3 Mul(const Matrix& m, Vec3 v) { return { Dot(m[0], v), Dot(m[1], v), Dot(m[2], v) }; }
	static Matrix Mul(const Matrix& a, const Matrix& b)
	{
		Matrix r;
		for (int i = 0; i < 3; ++i)
			r[i] = b[0] * a[i].x + b[1] * a[i].y + b[2] * a[i].z;
		return r;
	}
	static Matrix Rotation(Vec3 w)  // axis times angle
	{
		const float a = Length(w);
		if (a < 1e-6f)
			return Same;
		const Vec3 k = w * (1 / a);
		const float c = std::cos(a), s = std::sin(a), t = 1 - c;
		return { Vec3{ c + k.x * k.x * t, k.x * k.y * t - k.z * s, k.x * k.z * t + k.y * s },
			Vec3{ k.y * k.x * t + k.z * s, c + k.y * k.y * t, k.y * k.z * t - k.x * s },
			Vec3{ k.z * k.x * t - k.y * s, k.z * k.y * t + k.x * s, c + k.z * k.z * t } };
	}

	// The turn that would bring m back to where it started
	static Vec3 Homeward(const Matrix& m)
	{
		const Vec3 v{ m[1].z - m[2].y, m[2].x - m[0].z, m[0].y - m[1].x };
		const float s = Length(v), c = m[0].x + m[1].y + m[2].z - 1;
		return s < 1e-5f ? Vec3{} : v * (std::atan2(s, c) / s);
	}

	Vec3 PlantModel::Carry(const Bend& bend, std::uint32_t by, Vec3 p, Matrix* turn) const
	{
		if (!bend.grown) {
			if (turn)
				for (int i = 0; i < 3; ++i) {
					const Vec3 axis{ i == 0 ? 1.f : 0.f, i == 1 ? 1.f : 0.f, i == 2 ? 1.f : 0.f };
					const Vec3 column = bend.Turn(axis, bend.AngleAt(p));
					(*turn)[0].*(i == 0 ? &Vec3::x : i == 1 ? &Vec3::y : &Vec3::z) = column.x;
					(*turn)[1].*(i == 0 ? &Vec3::x : i == 1 ? &Vec3::y : &Vec3::z) = column.y;
					(*turn)[2].*(i == 0 ? &Vec3::x : i == 1 ? &Vec3::y : &Vec3::z) = column.z;
				}
			return bend.Apply(p);
		}
		// Blend across joints so stems curve instead of folding
		const auto own = section[by];
		const auto& s = sections[own];
		const float along = s.end - s.start > 0.01f ? std::clamp((distance[by] - s.start) / (s.end - s.start), 0.f, 1.f) : 0.5f;
		const auto other = along < 0.5f ? (s.parent >= 0 ? std::uint32_t(s.parent) : own) : (onward[by] != None ? onward[by] : own);
		const float share = std::fabs(along - 0.5f);
		auto at = [&](std::uint32_t k) { return bend.moved[k] + Mul(bend.turn[k], p - bend.joint[k]); };
		if (turn)
			for (int i = 0; i < 3; ++i)
				(*turn)[i] = bend.turn[own][i] * (1 - share) + bend.turn[other][i] * share;
		return at(own) * (1 - share) + at(other) * share;
	}

	static bool Crosses(const std::array<Vec3, 3>& s, const std::array<Vec3, 3>& t)
	{
		auto through = [](const std::array<Vec3, 3>& e, const std::array<Vec3, 3>& f) {
			const Vec3 u = f[1] - f[0], v = f[2] - f[0], n = Cross(u, v);
			const float nn = Dot(n, n);
			if (nn < 1e-14f)
				return false;
			for (int i = 0; i < 3; ++i) {
				const Vec3 a = e[i], b = e[(i + 1) % 3];
				const float da = Dot(a - f[0], n), db = Dot(b - f[0], n);
				if ((da > 0) == (db > 0))
					continue;
				const Vec3 d = a + (b - a) * (da / (da - db)) - f[0];
				const float y = Dot(Cross(d, v), n) / nn, z = Dot(Cross(u, d), n) / nn;
				if (y >= 0 && z >= 0 && y + z <= 1)
					return true;
			}
			return false;
		};
		return through(s, t) || through(t, s);
	}

	std::vector<PlantModel::Meeting> PlantModel::Meetings(const std::vector<Vec3>& placed, const std::vector<std::uint8_t>* member) const
	{
		const float size = settings.detail * 2;
		std::unordered_map<Cell, std::vector<std::uint32_t>, CellHash> grid;
		std::vector<std::array<Vec3, 3>> shape(pieces.size());
		std::vector<std::uint32_t> home(pieces.size());
		std::vector<Meeting> found;
		Vec3 near{ Far, Far, Far }, far{ -Far, -Far, -Far };
		std::uint32_t whose = None;
		auto each = [&](std::uint32_t i, bool insert) {
			Vec3 l = shape[i][0], h = l;
			for (auto p : shape[i]) {
				l = { std::min(l.x, p.x), std::min(l.y, p.y), std::min(l.z, p.z) };
				h = { std::max(h.x, p.x), std::max(h.y, p.y), std::max(h.z, p.z) };
			}
			if (insert) {
				near = { std::min(near.x, l.x), std::min(near.y, l.y), std::min(near.z, l.z) };
				far = { std::max(far.x, h.x), std::max(far.y, h.y), std::max(far.z, h.z) };
			} else if (l.x > far.x || h.x < near.x || l.y > far.y || h.y < near.y || l.z > far.z || h.z < near.z)
				return;
			const auto a = CellOf(l, size), b = CellOf(h, size);
			for (int x = a.x; x <= b.x; ++x)
				for (int y = a.y; y <= b.y; ++y)
					for (int z = a.z; z <= b.z; ++z) {
						const auto it = insert ? grid.try_emplace({ x, y, z }).first : grid.find({ x, y, z });
						if (it == grid.end())
							continue;
						for (auto j : it->second) {
							const auto s = home[i], t = home[j];
							if (s == t || sections[s].parent == std::int32_t(t) || sections[t].parent == std::int32_t(s))
								continue;
							if (Crosses(shape[i], shape[j]))
								found.push_back(std::minmax(s, t));
						}
						if (insert)
							it->second.push_back(i);
					}
		};
		std::vector<std::uint32_t> others;
		for (std::uint32_t i = 0; i < pieces.size(); ++i) {
			const auto& v = pieces[i].v;
			shape[i] = { placed[point[v[0]]], placed[point[v[1]]], placed[point[v[2]]] };
			home[i] = std::max({ section[point[v[0]]], section[point[v[1]]], section[point[v[2]]] });
			if (!member || (*member)[home[i]]) {
				if (member && whose == None)
					whose = plant[point[v[0]]];
				each(i, true);
			} else
				others.push_back(i);
		}
		for (auto i : others)
			if (plant[point[pieces[i].v[0]]] == whose)
				each(i, false);
		std::sort(found.begin(), found.end());
		found.erase(std::unique(found.begin(), found.end()), found.end());
		return found;
	}

	std::vector<std::array<Vec3, 3>> PlantModel::Visible(const Mesh& mesh, const Transform& transform, std::vector<float>* weights) const
	{
		std::vector<std::array<Vec3, 3>> out;
		const float size = std::max(2.f, settings.detail);
		for (std::size_t s = 0; s < mesh.triangles.size(); ++s) {
			const auto& t = mesh.triangles[s];
			const Vertex &a = mesh.vertices[t[0]], &b = mesh.vertices[t[1]], &c = mesh.vertices[t[2]];
			const auto shape = s < mesh.shape.size() ? mesh.shape[s] : 0;
			const auto* alpha = s < mesh.alphaTested.size() && mesh.alphaTested[s] && shape < alphas.size() && !alphas[shape].texels.empty() ? &alphas[shape] : nullptr;
			const float longest = std::max({ Length(a.pos - b.pos), Length(b.pos - c.pos), Length(c.pos - a.pos) });
			const int n = alpha ? std::clamp(int(std::ceil(longest / size)), 1, 64) : 1;
			auto at = [&](float x, float y) { return a.pos + (b.pos - a.pos) * (x / n) + (c.pos - a.pos) * (y / n); };
			auto add = [&](std::array<std::pair<int, int>, 3> g) {
				if (alpha) {
					auto uv = [&](std::pair<int, int> p) {
						const float f = float(p.first) / n, h = float(p.second) / n;
						return std::array{ a.u + (b.u - a.u) * f + (c.u - a.u) * h, a.v + (b.v - a.v) * f + (c.v - a.v) * h };
					};
					const bool seen = alpha->Touches({ uv(g[0]), uv(g[1]), uv(g[2]) });
					if (!seen)
						return;
				}
				if (weights) {
					const float f = float(g[0].first + g[1].first + g[2].first) / (3 * n), h = float(g[0].second + g[1].second + g[2].second) / (3 * n);
					weights->push_back(a.color[3] + (b.color[3] - a.color[3]) * f + (c.color[3] - a.color[3]) * h);
				}
				out.push_back({ transform.Apply(at(float(g[0].first), float(g[0].second))), transform.Apply(at(float(g[1].first), float(g[1].second))), transform.Apply(at(float(g[2].first), float(g[2].second))) });
			};
			for (int i = 0; i < n; ++i)
				for (int j = 0; i + j < n; ++j) {
					add({ { { i, j }, { i + 1, j }, { i, j + 1 } } });
					if (i + j + 1 < n)
						add({ { { i + 1, j }, { i + 1, j + 1 }, { i, j + 1 } } });
				}
		}
		return out;
	}

	int PlantModel::Scrub(Mesh& mesh, const Transform& transform, const Obstacles& obstacles) const
	{
		constexpr int Parts = 8;
		int removed = 0;
		Mesh out;
		out.vertices = mesh.vertices;
		// Roots may be buried, anything further out may not
		auto buried = [&](Vec3 p) {
			float height;
			Vec3 n;
			const Vec3 w = transform.Apply(p);
			if (!obstacles.Ground(w.x, w.y, height, n) || w.z > height - 1)
				return false;
			for (std::uint32_t i = 0; i < points.size(); ++i)
				if (previous[i] == None && Length(points[i] - p) * transform.scale < 12)
					return false;
			return true;
		};
		auto touches = [&](Vec3 a, Vec3 b, Vec3 c) {
			if (buried(a) || buried(b) || buried(c))
				return true;
			a = transform.Apply(a), b = transform.Apply(b), c = transform.Apply(c);
			return obstacles.HitsSegment(a, b) || obstacles.HitsSegment(b, c) || obstacles.HitsSegment(c, a) || obstacles.Pierces(a, b, c) || obstacles.Contains(a) || obstacles.Contains(b) || obstacles.Contains(c);
		};
		for (std::size_t s = 0; s < mesh.triangles.size(); ++s) {
			const auto t = mesh.triangles[s];
			const auto card = mesh.alphaTested[s], shape = mesh.shape[s];
			const auto* alpha = card && shape < alphas.size() && !alphas[shape].texels.empty() ? &alphas[shape] : nullptr;
			auto seen = [&](const Vertex& a, const Vertex& b, const Vertex& c) { return !alpha || alpha->Touches({ { { a.u, a.v }, { b.u, b.v }, { c.u, c.v } } }); };
			auto keep = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) {
				out.triangles.push_back({ a, b, c });
				out.alphaTested.push_back(card);
				out.shape.push_back(shape);
			};
			auto refine = [&](auto& self, std::uint32_t a, std::uint32_t b, std::uint32_t c, int depth) -> void {
				if (!touches(out.vertices[a].pos, out.vertices[b].pos, out.vertices[c].pos)) {
					keep(a, b, c);
					return;
				}
				if (!seen(out.vertices[a], out.vertices[b], out.vertices[c])) {
					if (depth == 0)
						keep(a, b, c);
					return;
				}
				const float longest = std::max({ Length(out.vertices[a].pos - out.vertices[b].pos), Length(out.vertices[b].pos - out.vertices[c].pos), Length(out.vertices[c].pos - out.vertices[a].pos) });
				if (depth == Parts || longest < 0.4f) {
					++removed;
					return;
				}
				std::array<std::uint32_t, 3> m;
				const std::array<std::uint32_t, 3> v{ a, b, c };
				for (int i = 0; i < 3; ++i) {
					m[i] = std::uint32_t(out.vertices.size());
					out.vertices.push_back(Mix(out.vertices[v[i]], out.vertices[v[(i + 1) % 3]], 0.5f));
				}
				self(self, a, m[0], m[2], depth + 1);
				self(self, m[0], b, m[1], depth + 1);
				self(self, m[2], m[1], c, depth + 1);
				self(self, m[0], m[1], m[2], depth + 1);
			};
			refine(refine, t[0], t[1], t[2], 0);
		}
		if (removed) {
			std::vector<std::uint32_t> to(out.vertices.size(), None);  // drop vertices nothing uses
			std::vector<Vertex> used;
			for (auto& t : out.triangles)
				for (auto& v : t) {
					if (to[v] == None) {
						to[v] = std::uint32_t(used.size());
						used.push_back(out.vertices[v]);
					}
					v = to[v];
				}
			out.vertices = std::move(used);
			mesh = std::move(out);
		}
		return removed;
	}

	std::pair<Vec3, Vec3> PlantModel::PlantBounds(std::uint32_t k, const Transform& transform) const
	{
		Vec3 wl{ Far, Far, Far }, wh{ -Far, -Far, -Far };
		for (int i = 0; i < 8; ++i) {
			const auto p = transform.Apply({ i & 1 ? highest[k].x : lowest[k].x, i & 2 ? highest[k].y : lowest[k].y, i & 4 ? highest[k].z : lowest[k].z });
			wl = { std::min(wl.x, p.x), std::min(wl.y, p.y), std::min(wl.z, p.z) };
			wh = { std::max(wh.x, p.x), std::max(wh.y, p.y), std::max(wh.z, p.z) };
		}
		return { wl, wh };
	}

	Vec3 PlantModel::Foot(std::uint32_t k) const { return feet[k]; }

	std::pair<Vec3, Vec3> PlantModel::Bounds(const Transform& transform) const
	{
		Vec3 wl{ Far, Far, Far }, wh{ -Far, -Far, -Far };
		for (int i = 0; i < 8; ++i) {
			const auto p = transform.Apply({ i & 1 ? high.x : low.x, i & 2 ? high.y : low.y, i & 4 ? high.z : low.z });
			wl = { std::min(wl.x, p.x), std::min(wl.y, p.y), std::min(wl.z, p.z) };
			wh = { std::max(wh.x, p.x), std::max(wh.y, p.y), std::max(wh.z, p.z) };
		}
		return { wl, wh };
	}

	std::vector<Field::Bit> Field::Near(Vec3 low, Vec3 high) const
	{
		std::vector<Bit> out;
		for (int x = int(std::floor(low.x / Tile)); x <= int(std::floor(high.x / Tile)); ++x)
			for (int y = int(std::floor(low.y / Tile)); y <= int(std::floor(high.y / Tile)); ++y)
				if (const auto it = tiles.find({ x, y }); it != tiles.end())
					for (auto b : it->second) {
						const auto& t = units[b.unit].tissue[b.index];
						auto beyond = [&](float Vec3::*axis) { return std::min({ t[0].*axis, t[1].*axis, t[2].*axis }) > high.*axis || std::max({ t[0].*axis, t[1].*axis, t[2].*axis }) < low.*axis; };
						if (!beyond(&Vec3::x) && !beyond(&Vec3::y) && !beyond(&Vec3::z))
							out.push_back(b);
					}
		std::sort(out.begin(), out.end(), [](Bit a, Bit b) { return std::pair(a.unit, a.index) < std::pair(b.unit, b.index); });
		out.erase(std::unique(out.begin(), out.end(), [](Bit a, Bit b) { return a.unit == b.unit && a.index == b.index; }), out.end());
		return out;
	}

	void Field::Settle(std::uint32_t id)
	{
		for (std::uint32_t i = 0; i < units[id].tissue.size(); ++i) {
			const auto& t = units[id].tissue[i];
			const auto [x0, x1] = std::minmax({ t[0].x, t[1].x, t[2].x });
			const auto [y0, y1] = std::minmax({ t[0].y, t[1].y, t[2].y });
			for (int x = int(std::floor(x0 / Tile)); x <= int(std::floor(x1 / Tile)); ++x)
				for (int y = int(std::floor(y0 / Tile)); y <= int(std::floor(y1 / Tile)); ++y)
					tiles[{ x, y }].push_back({ id, i });
		}
	}

	void Field::Lift(std::uint32_t id)
	{
		for (auto& [_, bits] : tiles)
			std::erase_if(bits, [&](Bit b) { return b.unit == id; });
	}

	std::pair<Vec3, Vec3> Field::Room(const Unit& u) const
	{
		const auto [low, high] = items[u.item].model->PlantBounds(u.plant, u.seat);
		const float spread = (high.z - low.z) * 0.75f;  // room a bent shoot can swing into
		return { low - Vec3{ spread, spread, spread }, high + Vec3{ spread, spread, spread } };
	}

	// Grows one plant clear of the world and the given tissue
	void Field::Fit(Unit& u, const Triangles& others) const
	{
		const auto& model = *items[u.item].model;
		const Obstacles around(world, others);
		auto& r = u.result;
		r = model.Trim(u.seat, around, u.plant, true);
		if (r.state != Result::State::Removed) {
			r.slivers = model.Scrub(r.mesh, u.seat, around);
			if (r.mesh.triangles.empty())
				r.state = Result::State::Removed;
			else if (r.slivers)
				r.state = Result::State::Changed;
		}
		u.tissue.clear();
		u.weights.clear();
		u.area = 0;
		if (r.state == Result::State::Removed)
			return;
		u.tissue = model.Visible(r.mesh, u.seat, &u.weights);
		for (const auto& t : u.tissue)
			u.area += Length(Cross(t[1] - t[0], t[2] - t[0])) * 0.5f;
	}

	// Two plants that meet both bend, as they would growing side by side. The newcomer first
	// grows as if the others had leaned out of its way, then the others grow around it for real.
	void Field::Add(std::uint32_t id)
	{
		auto& mine = units[id];
		Fit(mine, {});
		if (mine.result.state == Result::State::Removed)
			return;
		const auto [low, high] = Room(mine);
		const auto near = Near(low, high);
		std::set<std::uint32_t> touched;
		{
			Obstacles self;
			std::vector<Vec3> v;
			std::vector<std::array<std::uint32_t, 3>> t;
			for (const auto& q : mine.tissue) {
				const auto n = std::uint32_t(v.size());
				v.insert(v.end(), q.begin(), q.end());
				t.push_back({ n, n + 1, n + 2 });
			}
			self.Add(v, t, false);
			self.Build();
			for (auto b : near) {
				const auto& q = units[b.unit].tissue[b.index];
				if (!touched.contains(b.unit) && (self.HitsSegment(q[0], q[1]) || self.HitsSegment(q[1], q[2]) || self.HitsSegment(q[2], q[0]) || self.Pierces(q[0], q[1], q[2])))
					touched.insert(b.unit);
			}
		}
		if (touched.empty())
			return;
		const float natural = mine.area;
		Triangles others;
		for (auto b : near)
			others.push_back(units[b.unit].tissue[b.index]);
		std::optional<Unit> alone;  // only worked out when sharing costs tissue
		auto aloneLoss = [&] {
			if (!alone) {
				alone = mine;
				Fit(*alone, others);
			}
			return natural - alone->area;
		};

		// Only the closest few move; a plant deep in a crowd does not push all of it around
		std::vector<std::uint32_t> giving;
		for (auto u : touched)
			if (units[u].item != mine.item)  // contact within one mesh is mostly the artist's
				giving.push_back(u);
		auto away = [&](std::uint32_t u) { return std::hypot(units[u].foot.x - mine.foot.x, units[u].foot.y - mine.foot.y); };
		std::sort(giving.begin(), giving.end(), [&](auto a, auto b) { return away(a) < away(b); });
		giving.resize(std::min<std::size_t>(giving.size(), 3));
		for (float lean : giving.empty() ? std::vector<float>{} : std::vector{ 0.25f, 0.5f }) {
			if (lean > 0.3f && aloneLoss() < natural * 0.15f)
				break;
			Triangles leaned;
			for (auto b : near) {
				auto t = units[b.unit].tissue[b.index];
				if (std::find(giving.begin(), giving.end(), b.unit) != giving.end()) {
					const auto& u = units[b.unit];
					Vec3 out{ u.foot.x - mine.foot.x, u.foot.y - mine.foot.y, 0 };
					out = Length(out) > 0.1f ? out * (1 / Length(out)) : Vec3{ 1, 0, 0 };
					for (auto& p : t) {
						const Vec3 d = p - u.foot;
						const float a = lean * std::clamp(d.z / std::max(1.f, u.height), 0.f, 1.f), along = Dot(d, out);
						p = p + out * (along * (std::cos(a) - 1) + d.z * std::sin(a)) + Vec3{ 0, 0, -along * std::sin(a) + d.z * (std::cos(a) - 1) };
					}
				}
				leaned.push_back(t);
			}
			Unit first = mine;
			Fit(first, leaned);
			if (first.result.state == Result::State::Removed)
				continue;
			float loss = natural - first.area;
			if (loss > natural * 0.01f && loss > aloneLoss() + natural * 0.01f)
				continue;
			std::map<std::uint32_t, Unit> now;
			for (auto g : giving) {
				Unit u = units[g];
				const auto [l, h] = Room(u);
				Triangles rest = first.tissue;
				for (auto b : Near(l, h))
					if (b.unit != g && !now.contains(b.unit))
						rest.push_back(units[b.unit].tissue[b.index]);
				for (const auto& [_, o] : now)
					rest.insert(rest.end(), o.tissue.begin(), o.tissue.end());
				Fit(u, rest);
				loss += units[g].area - u.area;
				now.emplace(g, std::move(u));
			}
			if (loss > natural * 0.01f && loss > aloneLoss() + natural * 0.01f)
				continue;
			for (auto& [g, u] : now) {
				Lift(g);
				units[g] = std::move(u);
				Settle(g);
			}
			mine = std::move(first);
			++shared;
			return;
		}
		aloneLoss();
		mine = std::move(*alone);
	}

	std::size_t Field::Place(const PlantModel& model, const Transform& transform, bool sways)
	{
		const auto item = std::uint32_t(items.size());
		items.push_back({ &model, transform, sways, {} });
		for (std::uint32_t k = 0; k < model.PlantCount(); ++k) {
			Unit u;
			u.item = item;
			u.plant = k;
			u.seat = transform;
			// Stand each plant on the ground under its own base, not under the middle of the mesh
			float ground;
			Vec3 normal;
			const Vec3 foot = transform.Apply(model.Foot(k));
			if (world.Ground(foot.x, foot.y, ground, normal) && std::fabs(ground - foot.z) > 1) {
				u.seat.move.z += ground - foot.z;
				u.shift = transform.TurnBack({ 0, 0, ground - foot.z }) * (1 / transform.scale);
				u.moved = true;
			}
			u.foot = u.seat.Apply(model.Foot(k));
			u.height = model.PlantBounds(k, u.seat).second.z - u.foot.z;
			const auto id = std::uint32_t(units.size());
			units.push_back(std::move(u));
			items[item].units.push_back(id);
			Add(id);
			Settle(id);
		}
		return item;
	}

	std::vector<Result> Field::Finish() const
	{
		std::vector<Result> out;
		for (std::uint32_t i = 0; i < items.size(); ++i) {
			const auto& item = items[i];
			std::vector<Result> each;
			bool changed = false;
			for (auto id : item.units) {
				auto r = units[id].result;
				if (r.state != Result::State::Removed) {
					if (item.sways) {
						// Plants that stand still are faces to slide along; the rest move with this one
						auto [low, high] = Room(units[id]);
						const Vec3 reach{ Guard::Reach, Guard::Reach, Guard::Reach };
						Triangles still;
						std::vector<Tissue> moving;
						for (auto b : Near(low - reach, high + reach)) {
							const auto& u = units[b.unit];
							if (u.item == i)
								continue;
							if (items[u.item].sways)
								moving.push_back({ u.tissue[b.index], u.weights[b.index], u.item, items[u.item].transform.move });
							else
								still.push_back(u.tissue[b.index]);
						}
						if (AddGuards(r.mesh, units[id].seat, Obstacles(world, still), moving)) {
							r.guarded = true;
							r.state = Result::State::Changed;
						}
					}
					if (units[id].moved) {
						for (auto& v : r.mesh.vertices)
							v.pos = v.pos + units[id].shift;
						r.state = Result::State::Changed;
						r.reseated = 1;
					}
				}
				changed |= r.state != Result::State::Untouched;
				each.push_back(std::move(r));
			}
			Result total;
			if (changed) {
				total.state = Result::State::Removed;
				for (const auto& r : each) {
					total.plantsRemoved += r.plantsRemoved;
					total.bent += r.bent;
					total.forced += r.forced;
					total.sectionsRemoved += r.sectionsRemoved;
					total.leavesRemoved += r.leavesRemoved;
					total.nubs += r.nubs;
					total.slivers += r.slivers;
					total.reseated += r.reseated;
					total.guarded |= r.guarded;
					if (r.state == Result::State::Removed)
						continue;
					total.state = Result::State::Changed;
					const auto base = std::uint32_t(total.mesh.vertices.size());
					total.mesh.vertices.insert(total.mesh.vertices.end(), r.mesh.vertices.begin(), r.mesh.vertices.end());
					for (auto t : r.mesh.triangles)
						total.mesh.triangles.push_back({ t[0] + base, t[1] + base, t[2] + base });
					total.mesh.alphaTested.insert(total.mesh.alphaTested.end(), r.mesh.alphaTested.begin(), r.mesh.alphaTested.end());
					total.mesh.shape.insert(total.mesh.shape.end(), r.mesh.shape.begin(), r.mesh.shape.end());
				}
			}
			out.push_back(std::move(total));
		}
		return out;
	}

	std::vector<Vec3> PlantModel::Centres() const
	{
		std::vector<Vec3> centre(sections.size());
		std::vector<float> count(sections.size(), 0);
		for (std::uint32_t i = 0; i < points.size(); ++i) {
			centre[section[i]] = centre[section[i]] + points[i];
			++count[section[i]];
		}
		for (std::size_t k = 0; k < sections.size(); ++k)
			centre[k] = centre[k] * (1 / count[k]);
		return centre;
	}

	static constexpr float Skin = 0.02f;  // how far tissue may sink into the ground before it counts

	static bool Underground(const Obstacles& obstacles, Vec3 world)
	{
		float height;
		Vec3 normal;
		return obstacles.Ground(world.x, world.y, height, normal) && world.z < height - Skin;
	}

	std::vector<std::uint8_t> PlantModel::Rooted(const Transform& transform, const Obstacles& obstacles) const
	{
		std::vector<std::uint8_t> below(sections.size(), 0), rooted(sections.size(), 1);
		if (!obstacles.HasLand())
			return rooted;
		for (std::uint32_t i = 0; i < points.size(); ++i)
			if (!below[section[i]])
				below[section[i]] = Underground(obstacles, transform.Apply(points[i]));
		for (std::size_t k = 0; k < sections.size(); ++k)
			if (const auto parent = sections[k].parent; parent >= 0)
				// Only the base may be buried. A frond that runs into a hillside is not a root.
				rooted[k] = rooted[parent] && below[parent] && (sections[k].low <= settings.groundHeight || sections[k].start * transform.scale <= 6);
		return rooted;
	}

	bool PlantModel::Covered(Vec3 p, const Transform& transform, const Obstacles& obstacles) const
	{
		Vec3 at, normal;
		const Vec3 w = transform.Apply(p);
		return obstacles.Solid().Cast(w, w + Vec3{ 0, 0, (high.z - low.z) * 1.5f * transform.scale }, at, normal);
	}

	bool PlantModel::Stuck(const std::vector<std::uint8_t>& member, const Transform& transform, const Obstacles& obstacles, const Bend& bend, std::vector<std::uint8_t>& stuck) const
	{
		stuck.assign(sections.size(), 0);
		const auto rooted = Rooted(transform, obstacles);
		const bool land = obstacles.HasLand();
		std::vector<Vec3> placed(points.size());
		for (std::uint32_t i = 0; i < points.size(); ++i) {
			const bool mine = member[section[i]];
			const Vec3 p = mine ? Carry(bend, i, points[i]) : points[i];
			placed[i] = transform.Apply(p);
			if (mine && (land ? !rooted[section[i]] && Underground(obstacles, placed[i]) : p.z < std::min(points[i].z, 0.f) - Skin))
				stuck[section[i]] = 1;
			if (mine && !stuck[section[i]] && obstacles.Contains(placed[i]))
				stuck[section[i]] = 1;
		}
		auto blame = [&](std::uint32_t outer) {
			if (!member[section[outer]])
				return false;
			stuck[section[outer]] = 1;
			return true;
		};
		for (auto [a, b] : edges)
			if ((member[section[a]] || member[section[b]]) && obstacles.HitsSegment(placed[a], placed[b]) && !blame(distance[a] > distance[b] ? a : b))
				return false;
		for (const auto& p : pieces) {
			std::array<std::uint32_t, 3> t{ point[p.v[0]], point[p.v[1]], point[p.v[2]] };
			if ((member[section[t[0]]] || member[section[t[1]]] || member[section[t[2]]]) && obstacles.Pierces(placed[t[0]], placed[t[1]], placed[t[2]]))
				if (!blame(*std::max_element(t.begin(), t.end(), [&](auto l, auto r) { return distance[l] < distance[r]; })))
					return false;
		}
		// Bending must not push the plant through itself
		std::vector<Vec3> own(points.size());
		for (std::uint32_t i = 0; i < points.size(); ++i)
			own[i] = member[section[i]] ? Carry(bend, i, points[i]) : points[i];
		for (auto [a, b] : Meetings(own, &member)) {
			auto known = [&](std::int64_t s, std::int64_t t) { return s >= 0 && t >= 0 && std::binary_search(native.begin(), native.end(), Meeting(std::minmax(std::uint32_t(s), std::uint32_t(t)))); };
			const std::int64_t pa = sections[a].parent, pb = sections[b].parent;
			if (known(a, b) || known(pa, b) || known(a, pb) || known(pa, pb) || plant[sections[a].entry] != plant[sections[b].entry])
				continue;
			stuck[member[b] && (!member[a] || sections[b].leaf || sections[b].start > sections[a].start) ? b : a] = 1;
		}

		// A tip pushed underneath an object has to come out into the open. If it does not, it is
		// lost back to its last fork. Tips that always lived under a ledge are left alone.
		const auto centre = Centres();
		for (std::uint32_t k = 0; k < sections.size(); ++k) {
			if (!member[k] || std::any_of(sections[k].children.begin(), sections[k].children.end(), [&](auto c) { return member[c]; }))
				continue;
			const auto by = sections[k].entry;
			if (!Covered(Carry(bend, by, centre[k]), transform, obstacles) || (Covered(centre[k], transform, obstacles) && !obstacles.Contains(transform.Apply(centre[k]))))
				continue;
			auto from = k;
			while (sections[from].parent >= 0 && member[sections[from].parent]) {
				const auto parent = std::uint32_t(sections[from].parent);
				if (std::count_if(sections[parent].children.begin(), sections[parent].children.end(), [&](auto c) { return member[c]; }) > 1)
					break;
				from = parent;
			}
			stuck[from] = 1;
		}

		// A leaf is lost whole, and anything growing from a lost part goes too
		std::vector<std::uint8_t> leafLost(floating.size(), 0);
		for (std::size_t k = 0; k < sections.size(); ++k)
			if (stuck[k] && sections[k].leaf)
				leafLost[part[sections[k].entry]] = 1;
		for (std::size_t k = 0; k < sections.size(); ++k)
			if (member[k])
				stuck[k] |= leafLost[part[sections[k].entry]] || (sections[k].parent >= 0 && member[sections[k].parent] && stuck[sections[k].parent]);
		return true;
	}

	// Grow the shoot out from its base as an elastic stem. It keeps its natural form until it
	// touches something, then slides along the surface. Each contact pushes back on the stem,
	// and every joint turns by the leverage on it divided by its stiffness, as in a real beam.
	bool PlantModel::Grow(std::uint32_t top, const std::vector<std::uint8_t>& member, const Transform& transform, const Obstacles& obstacles, Bend& bend) const
	{
		const bool woody = settings.kind == Kind::Woody;
		std::vector<std::uint32_t> mine;
		for (std::uint32_t c = top; c < sections.size(); ++c)
			if (member[c])
				mine.push_back(c);
		const auto centre = Centres();
		const auto rooted = Rooted(transform, obstacles);
		const bool land = obstacles.HasLand();
		std::vector<std::uint32_t> count(sections.size(), 0);
		std::vector<std::vector<std::uint32_t>> tissue(sections.size());
		for (std::uint32_t i = 0; i < points.size(); ++i) {
			const auto k = section[i];
			++count[k];
			if (member[k])
				tissue[k].push_back(i);
		}

		bend.grown = true;
		bend.turn.assign(sections.size(), Same);
		bend.joint = centre;
		std::vector<float> reach(sections.size(), 0), give(sections.size(), 0), recover(sections.size(), 0), limit(sections.size(), 0);
		for (auto it = mine.rbegin(); it != mine.rend(); ++it) {
			reach[*it] = std::max(reach[*it], sections[*it].end);
			if (*it != top)
				reach[sections[*it].parent] = std::max(reach[sections[*it].parent], reach[*it]);
		}
		const float length = std::max(1.f, reach[top] - sections[top].start);
		for (auto k : mine) {
			const auto parent = sections[k].parent;
			if (parent >= 0)
				bend.joint[k] = part[sections[k].entry] == part[previous[sections[k].entry]] ? (centre[k] + centre[parent]) * 0.5f : points[previous[sections[k].entry]];
			else {
				Vec3 foot;
				int feet = 0;
				for (auto i : tissue[k])
					if (distance[i] <= sections[k].start + settings.detail) {
						foot = foot + points[i];
						++feet;
					}
				bend.joint[k] = foot * (1.f / std::max(1, feet));
			}
			const float span = std::max(0.5f, sections[k].end - sections[k].start + settings.detail);
			// Stems are thickest, and stiffest, where most of the plant is still ahead of them
			const float thick = 0.3f + 0.7f * std::min(1.f, (reach[k] - sections[k].start) / length);
			give[k] = span / (woody ? thick * thick * thick * thick : thick * thick);
			recover[k] = span / (length * (woody ? 0.3f : 0.9f));
			limit[k] = span / (woody ? 6 + 20 * thick : 6 + 6 * thick);  // tightest curl before it would snap
		}
		bend.moved = bend.joint;

		struct Touch { std::uint32_t by; std::uint32_t in; float push{}; Vec3 normal; Vec3 seen{ Far, Far, Far }; float room{}; Vec3 held{ Far, Far, Far }; Vec3 out; float deep{}; };
		std::vector<Touch> touches;  // the outline of each section
		for (auto k : mine) {
			std::vector<std::uint32_t> chosen;
			for (auto axis : { &Vec3::x, &Vec3::y, &Vec3::z }) {
				const auto [a, b] = std::minmax_element(tissue[k].begin(), tissue[k].end(), [&](auto l, auto r) { return points[l].*axis < points[r].*axis; });
				chosen.push_back(*a);
				chosen.push_back(*b);
			}
			std::sort(chosen.begin(), chosen.end());
			chosen.erase(std::unique(chosen.begin(), chosen.end()), chosen.end());
			for (auto i : chosen)
				touches.push_back({ i, k });
		}
		std::vector<Vec3> twist(sections.size()), load(sections.size()), leverage(sections.size());
		auto pose = [&] {
			for (auto k : mine) {
				const auto parent = sections[k].parent;
				const bool inner = k != top;
				bend.moved[k] = inner ? bend.moved[parent] + Mul(bend.turn[parent], bend.joint[k] - bend.joint[parent]) : bend.joint[k];
				bend.turn[k] = inner ? Mul(Rotation(twist[k]), bend.turn[parent]) : Rotation(twist[k]);
			}
		};
		auto rigid = [&](std::uint32_t k, Vec3 p) { return bend.moved[k] + Mul(bend.turn[k], p - bend.joint[k]); };

		// A shoot that meets a surface head-on has no sideways push. Real ones turn to the light,
		// so find the closest direction with open sky.
		Vec3 light;
		bool lit = false;
		auto findLight = [&](Vec3 from) {
			if (lit)
				return;
			lit = true;
			const Vec3 lean = centre[mine.back()] - bend.joint[top];
			float best = Far;
			for (int d = 0; d < 16; ++d) {
				const Vec3 way{ std::cos(d * 0.3926991f), std::sin(d * 0.3926991f), 0 };
				for (float r = settings.detail; r <= length * 2; r += settings.detail * 2) {
					const Vec3 low = transform.Apply(from + way * r), high = transform.Apply(from + way * r + Vec3{ 0, 0, length * 2 });
					Vec3 at, n;
					if (obstacles.Solid().Cast(low, high, at, n) || obstacles.Contains(low))
						continue;
					const float cost = r - (lean.x * way.x + lean.y * way.y) * 0.5f;
					if (cost < best) {
						best = cost;
						light = way;
					}
					break;
				}
			}
			if (best == Far) {
				const float l = std::hypot(lean.x, lean.y);
				light = l > 0.01f ? Vec3{ lean.x / l, lean.y / l, 0 } : Vec3{ 1, 0, 0 };
			}
		};

		// First as a springy stem. If that cannot get past, let it curl tighter, the way a
		// living stem grows into a shape. Stand further off if the fine outline still touches.
		// If a shoot ends up trapped underneath, let it reach sideways for the light.
		struct Try { float margin, supple, side; };
		constexpr auto Whole = std::numeric_limits<std::size_t>::max();
		std::size_t leastLost = Whole;
		Bend best;
		std::vector<std::uint8_t> shaded(sections.size(), 0);
		for (auto [margin, supple, side] : { Try{ 0.6f, 1, 0 }, Try{ 1.4f, 1, 0 }, Try{ 0.6f, 1, 1 }, Try{ 1, 2, 1 }, Try{ 2.4f, 2, 1 }, Try{ 1.4f, 3.5f, 2 } }) {
			if (side > 0)
				findLight(bend.joint[top]);
			std::fill(shaded.begin(), shaded.end(), 0);
			std::fill(twist.begin(), twist.end(), Vec3{});
			for (auto& t : touches) {
				t.push = 0;
				t.held = { Far, Far, Far };
			}
			pose();
			const float stride = settings.detail * 2;
			const int growth = std::max(1, int(std::ceil(length / stride))), rest = 60;
			for (int step = 0; step < growth + rest; ++step) {
				const float grown = sections[top].start + stride * (step + 1);
				if (side > 0)
					for (auto k : mine)
						shaded[k] = sections[k].start <= grown && Covered(rigid(k, centre[k]), transform, obstacles);
				for (int round = 0; round < (step < growth ? 5 : 1); ++round) {
					float change = 0;
					int pressing = 0;
					for (const auto& t : touches)
						pressing += t.push > 0;
					const float ease = 0.6f / std::sqrt(float(std::max(1, pressing)));
					for (auto& t : touches) {
						if (sections[t.in].start > grown)
							continue;
						const Vec3 p = rigid(t.in, points[t.by]);
						const auto parent = sections[t.in].parent;
						const Vec3 behind = t.in == top ? bend.joint[top] : rigid(std::uint32_t(parent), centre[parent]);
						float depth = -margin * 0.5f;
						Vec3 at, n;
						const Vec3 w = transform.Apply(p);
						bool fresh = true;
						if (Length(w - t.held) < margin * transform.scale * 0.08f) {
							// barely moved since the last look: still against the same surface
							t.normal = transform.TurnBack(t.out);
							depth = t.deep + Dot(t.held - w, t.out) / transform.scale;
							fresh = false;
						} else if (obstacles.Cast(transform.Apply(behind), w, at, n)) {
							t.normal = transform.TurnBack(n);
							depth = Dot(at - w, n) / transform.scale + margin;
						} else if (const float reach = margin * transform.scale * 2; Length(w - t.seen) + reach < t.room) {
							// still inside a space already known to be empty
						} else if (!obstacles.Nearest(w, reach * 4, at, n)) {
							t.seen = w;
							t.room = reach * 4;
						} else if (Length(w - at) >= reach) {
							t.seen = w;
							t.room = Length(w - at);
						} else {
							const float away = Length(w - at) / transform.scale;
							const bool within = obstacles.Contains(w);
							t.normal = transform.TurnBack(within ? n * -1.f : n);
							depth = within ? away + margin : margin - away;
						}
						if (fresh && depth > -margin * 0.5f) {
							t.held = w;
							t.out = transform.Turn(t.normal);
							t.deep = depth;
						} else if (fresh)
							t.held = { Far, Far, Far };
						float height;
						if (land) {
							if (!rooted[t.in] && obstacles.Ground(w.x, w.y, height, n))
								if (const float into = (height - w.z) * n.z / transform.scale + margin * 0.5f; into > std::max(0.f, depth)) {
									t.normal = transform.TurnBack(n);
									depth = into;
								}
						} else if (const float floor = std::min(points[t.by].z, 0.f); p.z < floor && depth < floor - p.z) {
							t.normal = { 0, 0, 1 };
							depth = floor - p.z;
						}
						if (depth <= 0 && t.push <= 0)
							continue;
						// How far the stem yields at this spot for one unit of push
						float yield = 0, room = 0;
						for (auto k = std::int32_t(t.in);; k = sections[k].parent) {
							const Vec3 arm = p - bend.moved[k], m = Cross(arm, t.normal);
							yield += give[k] * Dot(m, m);
							room += give[k] * Dot(arm, arm);
							if (std::uint32_t(k) == top)
								break;
						}
						if (yield < room * 0.05f && depth > 0) {
							findLight(p);
							t.normal = t.normal * 0.8f + (light - t.normal * Dot(light, t.normal)) * 0.6f;
							yield = std::max(yield, room * 0.15f);
						}
						if (yield > 1e-4f)
							t.push = std::max(0.f, t.push + ease * depth / yield);
					}
					std::fill(load.begin(), load.end(), Vec3{});
					std::fill(leverage.begin(), leverage.end(), Vec3{});
					for (const auto& t : touches)
						if (t.push > 0 && sections[t.in].start <= grown) {
							const Vec3 f = t.normal * t.push, p = rigid(t.in, points[t.by]);
							load[t.in] = load[t.in] + f;
							leverage[t.in] = leverage[t.in] + Cross(p, f);
						}
					for (auto it = mine.rbegin(); it != mine.rend(); ++it) {
						const auto k = *it;
						if (k != top) {
							const auto parent = sections[k].parent;
							load[parent] = load[parent] + load[k];
							leverage[parent] = leverage[parent] + leverage[k];
						}
						Vec3 want = (leverage[k] - Cross(bend.moved[k], load[k])) * give[k];
						// Growing tips turn back to their natural direction once there is room
						if (shaded[k]) {
							const Vec3 along = Mul(bend.turn[k], centre[k] - bend.joint[k]);
							if (const float l = Length(along); l > 0.01f)
								want = want + Cross(along * (1 / l), light) * std::min(0.6f, recover[k] * side * 2);
						} else if (k != top)
							want = want + Homeward(bend.turn[sections[k].parent]) * std::min(0.5f, recover[k]);
						if (const float l = Length(want), most = limit[k] * supple; l > most)
							want = want * (most / l);
						change = std::max(change, Length(want - twist[k]));
						twist[k] = twist[k] + (want - twist[k]) * 0.5f;
					}
					pose();
					if (change < 0.002f) {  // settled
						if (step >= growth)
							step = growth + rest;
						break;
					}
				}
			}
			std::vector<std::uint8_t> stuck;
			if (!Stuck(member, transform, obstacles, bend, stuck))
				continue;
			std::size_t lost = 0, all = 0;
			bool allowed = true;
			for (auto k : mine) {
				all += count[k];
				if (stuck[k]) {
					lost += count[k];
					allowed &= k != top && (woody || sections[k].leaf);  // a blade of grass is never clipped short
				}
			}
			if (!lost)
				return true;
			if (allowed && lost < leastLost && lost * (woody ? 3 : 7) < all) {
				leastLost = lost;
				best = bend;
				best.shed = stuck;
			}
		}
		if (leastLost == Whole)
			return false;
		bend = std::move(best);
		return true;
	}

	Result PlantModel::Trim(const Transform& transform, const Obstacles& obstacles, std::uint32_t only, bool rebuild) const
	{
		Result result;
		if (pieces.empty())
			return result;

		const auto [wl, wh] = Bounds(transform);
		if (!rebuild && !obstacles.HasLand() && !obstacles.Overlaps(wl, wh))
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
		// Plants left out of this call are treated as gone from the start
		auto left_out = [&](std::uint32_t k) { return only != All && k != only; };
		for (std::uint32_t k = 0; k < plantCount; ++k)
			doomed[k] = left_out(k);
		for (std::size_t i = 0; i < points.size(); ++i)
			if (previous[i] == None && !doomed[plant[i]] && obstacles.Contains(world[i]))
				doomed[plant[i]] = 1;
		for (auto [a, b] : edges)
			if (previous[a] == None && previous[b] == None && !doomed[plant[a]] && obstacles.Solid().HitsSegment(world[a], world[b]))
				doomed[plant[a]] = 1;
		if (obstacles.HasLand()) {  // a plant that never leaves the ground is not visible at all
			std::vector<std::uint8_t> seen(plantCount, 0);
			for (std::size_t i = 0; i < points.size(); ++i)
				if (!seen[plant[i]])
					seen[plant[i]] = !Underground(obstacles, world[i]);
			for (std::uint32_t k = 0; k < plantCount; ++k)
				doomed[k] |= !seen[k];
		}
		result.plantsRemoved = int(std::count(doomed.begin(), doomed.end(), 1)) - (only != All ? int(plantCount) - 1 : 0);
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
		auto hits = [&](const std::array<Vec3, 3>& w) {
			return obstacles.HitsSegment(w[0], w[1]) || obstacles.HitsSegment(w[1], w[2]) || obstacles.HitsSegment(w[2], w[0]) || obstacles.Pierces(w[0], w[1], w[2]) || obstacles.Contains(w[0]);
		};
		std::vector<std::uint8_t> fringeHit(fringe.size(), 0);
		for (std::size_t i = 0; i < fringe.size(); ++i) {
			const auto& v = fringe[i].v;
			if (only != All && std::any_of(v.begin(), v.end(), [&](auto p) { return point[p] != None && plant[point[p]] != only; }))
				continue;
			if (hits({ transform.Apply(verts[v[0]].pos), transform.Apply(verts[v[1]].pos), transform.Apply(verts[v[2]].pos) }))
				any = fringeHit[i] = 1;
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
			if (!doomed[plant[a]] && obstacles.HitsSegment(world[a], world[b]))
				contact(distance[a] > distance[b] ? a : b, std::min(distance[a], distance[b]));
		for (const auto& p : pieces) {
			std::array<std::uint32_t, 3> t{ point[p.v[0]], point[p.v[1]], point[p.v[2]] };
			if (!doomed[plant[t[0]]] && obstacles.Pierces(world[t[0]], world[t[1]], world[t[2]])) {
				std::sort(t.begin(), t.end(), [&](auto a, auto b) { return distance[a] < distance[b]; });
				contact(t[2], distance[t[0]]);
			}
		}
		if (obstacles.HasLand()) {
			const auto rooted = Rooted(transform, obstacles);
			for (std::uint32_t i = 0; i < points.size(); ++i)
				if (const auto k = section[i]; !rooted[k] && !doomed[plant[i]] && Underground(obstacles, world[i])) {
					any = clipped[k] = 1;
					clipStart[k] = std::min(clipStart[k], sections[k].start);
				}
		}
		const bool untouched = !any;
		if (!any && !rebuild)
			return result;

		// Trace each clipping section back to where its stem or branch begins
		std::vector<float> cutAt(sections.size(), Far);
		std::vector<std::uint8_t> traced(sections.size(), 0);
		for (std::uint32_t id = 0; id < sections.size(); ++id) {
			if (!clipped[id])
				continue;
			auto top = id;
			while (sections[top].parent >= 0 && !sections[top].loose) {
				const auto& parent = sections[sections[top].parent];
				if (settings.kind == Kind::Woody && sections[top].leaf && !parent.leaf)
					break;  // a leaf comes off at its joint
				const bool fork = std::any_of(parent.children.begin(), parent.children.end(), [&](auto c) {
					return c != top && !sections[c].loose && (sections[top].leaf || !sections[c].leaf) && sections[c].reach - parent.end >= settings.minBranch;
				});
				const bool own = sections[top].reach - parent.end >= settings.minBranch;
				if (fork && own && (settings.kind == Kind::Woody || parent.low <= settings.crownHeight))
					break;
				top = std::uint32_t(sections[top].parent);
			}
			// The stub must end before the part that clips
			const float stub = settings.kind == Kind::Woody ? settings.nubLength + sections[top].buried : 0;
			// A main stem has no joint to go back to, so it is cut just under the contact
			const bool stem = settings.kind == Kind::Woody && !sections[top].leaf && (sections[top].parent < 0 || sections[top].loose);
			cutAt[top] = std::min({ cutAt[top], stem ? Far : sections[top].start + stub, clipStart[id] });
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
		// Bend from the base of the shoot. If that fails, bend from further up, then branch by branch.
		std::vector<std::uint8_t> shed(sections.size(), 0);
		auto solve = [&](auto& self, std::uint32_t top) -> bool {
			std::vector<std::uint8_t> under(sections.size(), 0), clips(sections.size(), 0);
			under[top] = 1;
			for (auto c = top + 1; c < sections.size(); ++c)
				under[c] = sections[c].parent >= 0 && !sections[c].loose && under[sections[c].parent];
			for (auto c = std::uint32_t(sections.size()); c-- > top;)
				if (under[c]) {
					clips[c] |= clipped[c];
					if (clips[c] && c != top)
						clips[sections[c].parent] = 1;
				}
			std::vector<std::uint32_t> path{ top }, branches;
			while (true) {
				branches.clear();
				for (auto c : sections[path.back()].children)
					if (under[c] && clips[c])
						branches.push_back(c);
				if (clipped[path.back()] || branches.size() != 1)
					break;
				path.push_back(branches[0]);
			}
			std::uint32_t last = None;
			for (int step = 0; step < 4; ++step) {
				const auto pivot = path[(path.size() - 1) * step / 3];
				if (pivot == last)
					continue;
				last = pivot;
				std::vector<std::uint8_t> member(sections.size(), 0);
				member[pivot] = 1;
				for (auto c = pivot + 1; c < sections.size(); ++c)
					member[c] = under[c] && member[sections[c].parent];
				Bend bend;
				if (!Grow(pivot, member, transform, obstacles, bend)) {
					if (step < 3 && pivot != path.back())
						continue;  // try to grow from further up first
					bend = {};
					std::vector<std::uint8_t> stuck;
					if (!FindBend(pivot, member, transform, obstacles, bend) || !Stuck(member, transform, obstacles, bend, stuck) || std::count(stuck.begin(), stuck.end(), 1))
						continue;
				}
				for (std::uint32_t c = top; c < sections.size(); ++c)
					if (under[c]) {
						if (member[c]) {
							bendOf[c] = std::uint32_t(bends.size());
							shed[c] = !bend.shed.empty() && bend.shed[c];
						}
						cutAt[c] = Far;
						traced[c] = 0;
						settled[c] = 1;
					}
				bends.push_back(bend);
				return true;
			}
			if (clipped[path.back()] || branches.size() < 2)
				return false;
			const auto undo = std::tuple(bends, bendOf, cutAt, traced, settled, shed);
			bool all = true;
			for (auto c : branches)
				if (!self(self, c)) {
					all = false;
					float contactAt = Far;
					std::vector<std::uint8_t> inside(sections.size(), 0);
					inside[c] = 1;
					for (auto k = c; k < sections.size(); ++k) {
						inside[k] |= k != c && under[k] && inside[sections[k].parent];
						if (inside[k] && clipped[k])
							contactAt = std::min(contactAt, clipStart[k]);
					}
					cutAt[c] = std::min(sections[c].start + settings.nubLength + sections[c].buried, contactAt);
					traced[c] = 1;
				}
			if (!all && settings.kind == Kind::Herbaceous) {  // a soft stem is taken to the ground as a whole
				std::tie(bends, bendOf, cutAt, traced, settled, shed) = undo;
				return false;
			}
			for (std::uint32_t c = top; c < sections.size(); ++c)
				if (under[c])
					settled[c] = 1;
			cutAt[top] = Far;
			traced[top] = 0;
			return true;
		};
		if (settings.bend)
			for (std::uint32_t id = 0; id < sections.size(); ++id) {
				const auto parent = sections[id].parent;
				if (parent >= 0 && settled[parent] && !(sections[id].loose && bendOf[parent] != None)) {
					settled[id] = 1;
					continue;
				}
				if (!traced[id])
					continue;
				settled[id] = 1;
				const auto from = previous[sections[id].entry];
				if (from != None && lost[from])
					continue;  // its base is inside the object
				solve(solve, id);
			}
		std::vector<std::uint8_t> counted(floating.size(), 0);
		for (std::uint32_t id = 0; id < sections.size(); ++id)
			if (shed[id] && !(sections[id].parent >= 0 && shed[sections[id].parent]) && !std::exchange(counted[part[sections[id].entry]], 1))
				++result.leavesRemoved;
		for (std::uint32_t i = 0; i < points.size(); ++i)
			if (shed[section[i]])
				lost[i] = 1;
		result.bent = int(bends.size());
		result.forced = int(std::count_if(bends.begin(), bends.end(), [](const Bend& b) { return !b.grown; }));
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

		// Do not leave a bare stump behind
		std::vector<int> whole(plantCount, 0), left(plantCount, 0);
		std::vector<float> tall(plantCount, 0), stands(plantCount, 0);
		for (std::uint32_t i = 0; i < points.size(); ++i) {
			++whole[plant[i]];
			tall[plant[i]] = std::max(tall[plant[i]], distance[i]);
			if (keep(i) > 0) {
				++left[plant[i]];
				stands[plant[i]] = std::max(stands[plant[i]], distance[i]);
			}
		}
		auto stump = [&](std::uint32_t k) { return !doomed[k] && left[k] < whole[k] && (left[k] * 7 < whole[k] || stands[k] < tall[k] * 0.2f); };
		for (std::uint32_t i = 0; i < points.size(); ++i)
			if (stump(plant[i]))
				lost[i] = 1;
		for (std::uint32_t k = 0; k < plantCount; ++k)
			result.plantsRemoved += stump(k);

		std::vector<std::uint8_t> touched(source.triangles.size(), 0);
		bool survivors = false;
		for (const auto& p : pieces)
			for (auto v : p.v) {
				const bool stays = keep(point[v]) > 0;
				survivors |= stays;
				if (!stays || bendOf[section[point[v]]] != None)
					touched[p.source] = 1;
			}
		for (std::size_t i = 0; i < fringe.size(); ++i)
			if (fringeHit[i])
				touched[fringe[i].source] = 1;
		if (!survivors) {
			result.state = Result::State::Removed;
			return result;
		}

		auto& out = result.mesh;
		std::vector<std::uint32_t> remapSource(source.vertices.size(), None);
		auto useSource = [&](std::uint32_t v) {
			if (remapSource[v] == None) {
				remapSource[v] = std::uint32_t(out.vertices.size());
				out.vertices.push_back(source.vertices[v]);
			}
			return remapSource[v];
		};
		// Which tissue carries a vertex; transparent ones follow the closest tissue of that shoot
		std::vector<std::vector<std::uint32_t>> ofBend(bends.size());
		for (std::uint32_t i = 0; i < points.size(); ++i)
			if (const auto b = bendOf[section[i]]; b != None && bends[b].grown)
				ofBend[b].push_back(i);
		std::map<std::pair<std::uint32_t, std::uint32_t>, std::uint32_t> carrier;
		auto carriedBy = [&](std::uint32_t v, std::uint32_t with) {
			if (!bends[with].grown || (point[v] != None && bendOf[section[point[v]]] == with))
				return point[v];
			auto [it, fresh] = carrier.try_emplace({ v, with }, 0);
			if (fresh) {
				float best = Far;
				for (auto i : ofBend[with])
					if (const float d = Length(points[i] - verts[v].pos); d < best) {
						best = d;
						it->second = i;
					}
			}
			return it->second;
		};
		auto movedTo = [&](std::uint32_t v, std::uint32_t with) { return Carry(bends[with], carriedBy(v, with), verts[v].pos); };
		auto shaped = [&](std::uint32_t v, std::uint32_t with) {
			auto r = verts[v];
			if (with != None) {
				Matrix turn;
				r.pos = Carry(bends[with], carriedBy(v, with), r.pos, &turn);
				for (auto* d : { &r.normal, &r.tangent, &r.bitangent }) {
					*d = Mul(turn, *d);
					if (const float l = Length(*d); l > 1e-6f)
						*d = *d * (1 / l);
				}
			}
			return r;
		};
		std::map<std::pair<std::uint32_t, std::uint32_t>, std::uint32_t> placed;
		auto useWith = [&](std::uint32_t v, std::uint32_t with) {
			auto [it, fresh] = placed.try_emplace({ v, with }, std::uint32_t(out.vertices.size()));
			if (fresh)
				out.vertices.push_back(shaped(v, with));
			return it->second;
		};
		auto use = [&](std::uint32_t v) { return useWith(v, bendOf[section[point[v]]]); };
		auto addTriangle = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint8_t card, std::uint8_t shape) {
			out.triangles.push_back({ a, b, c });
			out.alphaTested.push_back(card);
			out.shape.push_back(shape);
		};
		for (std::uint32_t s = 0; s < source.triangles.size(); ++s)  // untouched triangles stay as authored
			if (!touched[s]) {
				const auto& t = source.triangles[s];
				addTriangle(useSource(t[0]), useSource(t[1]), useSource(t[2]), source.alphaTested[s], source.shape[s]);
			}

		// Cut points keyed by welded edge so the rim chains across UV seams
		using Key = std::pair<std::uint32_t, std::uint32_t>;
		std::map<Key, Key> rim;
		std::map<Key, std::pair<Vertex, std::uint8_t>> rimVertex;
		auto emitPiece = [&](const Piece& p) {
			const auto card = source.alphaTested[p.source], shape = source.shape[p.source];
			std::array<float, 3> k;
			int kept = 0;
			bool hard = false;
			for (int i = 0; i < 3; ++i) {
				k[i] = keep(point[p.v[i]]);
				kept += k[i] > 0;
				hard |= k[i] == -Far;
			}
			if (kept == 3) {
				addTriangle(use(p.v[0]), use(p.v[1]), use(p.v[2]), card, shape);
				return;
			}
			if (kept == 0 || hard)
				return;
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
				rimVertex.try_emplace(key, v, shape);
				(k[i] > 0 ? leave : enter) = key;
			}
			addTriangle(poly[0], poly[1], poly[2], card, shape);
			if (count == 4)
				addTriangle(poly[0], poly[2], poly[3], card, shape);
			if (!card)
				rim[enter] = leave;
		};

		// What happens to each piece: gone, partly cut, or kept with one shape (0 = as is, n = bend n-1)
		constexpr std::int32_t Empty = -3, Partial = -2, Gone = -1;
		std::vector<std::vector<std::pair<std::uint32_t, std::int32_t>>> onSource(source.triangles.size());  // index, fringe after pieces
		auto shapeOf = [&](std::uint32_t v) { return std::int32_t(bendOf[section[point[v]]] + 1); };
		std::vector<std::int32_t> verdict(pieces.size() + fringe.size(), Gone);
		for (std::uint32_t i = 0; i < pieces.size(); ++i) {
			const auto& p = pieces[i];
			if (!touched[p.source])
				continue;
			int whole = 0, gone = 0;
			for (auto v : p.v) {
				const float k = keep(point[v]);
				whole += k == Far;
				gone += k <= 0;
			}
			verdict[i] = gone == 3 ? Gone : whole == 3 && shapeOf(p.v[0]) == shapeOf(p.v[1]) && shapeOf(p.v[0]) == shapeOf(p.v[2]) ? shapeOf(p.v[0]) : Partial;
			onSource[p.source].push_back({ p.cell, std::int32_t(i) });
		}
		for (std::uint32_t i = 0; i < fringe.size(); ++i) {  // blade edges follow the blade they border
			const auto& p = fringe[i];
			if (!touched[p.source])
				continue;
			std::int32_t with = Empty;
			bool stays = true;
			for (auto v : p.v)
				if (point[v] != None) {
					stays &= keep(point[v]) > 0;
					if (with == Empty)
						with = shapeOf(v);
				}
			const auto bent = with > 0 ? std::uint32_t(with - 1) : None;
			if (!stays || (bent == None ? bool(fringeHit[i]) : hits({ transform.Apply(shaped(p.v[0], bent).pos), transform.Apply(shaped(p.v[1], bent).pos), transform.Apply(shaped(p.v[2], bent).pos) })))
				with = Gone;
			verdict[pieces.size() + i] = with;
			onSource[p.source].push_back({ p.cell, std::int32_t(pieces.size() + i) });
		}

		// Rebuild each touched triangle from the largest pieces that share one verdict,
		// splitting further only where a bend needs it to stay smooth and clear
		const float Smooth = std::max(0.15f, settings.detail * 0.12f);
		std::vector<std::int32_t> cells;
		for (std::uint32_t s = 0; s < source.triangles.size(); ++s) {
			if (!touched[s])
				continue;
			const auto grid = grids[s];
			const int n = grid.n;
			cells.assign(std::size_t(n) * n * 2, -1);
			for (auto [cell, item] : onSource[s])
				cells[cell] = item;
			auto build = [&](auto& self, int i, int j, int size, bool inverted) -> void {
				std::int32_t common = Empty;
				bool same = true;
				auto look = [&](int x, int y, int flip) {
					const auto item = cells[std::size_t(x * n + y) * 2 + flip];
					const auto v = item < 0 ? Empty : verdict[item];
					if (v == Empty)
						return;
					same &= common == Empty || common == v;
					common = v;
				};
				for (int x = 0; x < size && same; ++x)
					for (int y = 0; y < size && same; ++y) {
						const int d = x + y;
						if (inverted ? d >= size : d < size)
							look(i + x, j + y, 0);
						if (inverted ? d >= size - 1 : d < size - 1)
							look(i + x, j + y, 1);
					}
				if (same && (common == Empty || common == Gone))
					return;
				if (size == 1 && common == Partial) {
					emitPiece(pieces[cells[std::size_t(i * n + j) * 2 + inverted]]);
					return;
				}
				if (same && common >= 0) {
					const auto with = common ? std::uint32_t(common - 1) : None;
					std::array<std::uint32_t, 3> v = inverted ? std::array{ grid.At(i + size, j), grid.At(i + size, j + size), grid.At(i, j + size) } : std::array{ grid.At(i, j), grid.At(i + size, j), grid.At(i, j + size) };
					bool fine = true;
					if (common && size > 1) {
						const int h = size / 2;
						const std::array<std::uint32_t, 3> middle = inverted ? std::array{ grid.At(i + size, j + h), grid.At(i + h, j + size), grid.At(i + h, j + h) } : std::array{ grid.At(i + h, j), grid.At(i + h, j + h), grid.At(i, j + h) };
						std::array<Vec3, 3> w;
						for (int k = 0; k < 3; ++k) {
							const auto pa = movedTo(v[k], with), pb = movedTo(v[(k + 1) % 3], with);
							fine = fine && Length(movedTo(middle[k], with) - (pa + pb) * 0.5f) <= Smooth;
							w[k] = transform.Apply(pa);
						}
						fine = fine && !hits(w);
					}
					if (fine) {
						addTriangle(useWith(v[0], with), useWith(v[1], with), useWith(v[2], with), source.alphaTested[s], source.shape[s]);
						return;
					}
				}
				const int half = size / 2;
				if (inverted) {
					self(self, i + half, j + half, half, false);
					self(self, i + half, j, half, true);
					self(self, i + half, j + half, half, true);
					self(self, i, j + half, half, true);
				} else {
					self(self, i, j, half, false);
					self(self, i + half, j, half, false);
					self(self, i, j + half, half, false);
					self(self, i, j, half, true);
				}
			};
			build(build, 0, 0, n, false);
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
			Vertex centre = rimVertex.at(loop[0]).first;
			const auto shape = rimVertex.at(loop[0]).second;
			Vec3 sum;
			for (const auto& q : loop)
				sum = sum + rimVertex.at(q).first.pos;
			centre.pos = sum * (1.f / loop.size());
			Vec3 facing;
			for (std::size_t i = 0; i < loop.size(); ++i)
				facing = facing + Cross(rimVertex.at(loop[i]).first.pos - centre.pos, rimVertex.at(loop[(i + 1) % loop.size()]).first.pos - centre.pos);
			if (const float l = Length(facing); l > 1e-9f)
				facing = facing * (1 / l);
			centre.normal = facing;
			const auto base = std::uint32_t(out.vertices.size());
			out.vertices.push_back(centre);
			for (const auto& q : loop) {
				auto v = rimVertex.at(q).first;
				v.normal = facing;
				out.vertices.push_back(v);
			}
			for (std::uint32_t i = 0; i < loop.size(); ++i)
				addTriangle(base, base + 1 + i, base + 1 + (i + 1) % std::uint32_t(loop.size()), 0, shape);
			++result.nubs;
		}
		// Share identical vertices between neighbouring triangles
		std::map<std::array<std::int32_t, 9>, std::uint32_t> known;
		std::vector<std::uint32_t> to(out.vertices.size());
		std::vector<Vertex> merged;
		for (std::size_t i = 0; i < out.vertices.size(); ++i) {
			const auto& v = out.vertices[i];
			auto q = [](float x, float scale) { return std::int32_t(std::lround(x * scale)); };
			const auto [it, fresh] = known.try_emplace({ q(v.pos.x, 200), q(v.pos.y, 200), q(v.pos.z, 200), q(v.normal.x, 50), q(v.normal.y, 50), q(v.normal.z, 50), q(v.u, 4096), q(v.v, 4096), q(v.color[3], 100) }, std::uint32_t(merged.size()));
			if (fresh)
				merged.push_back(v);
			to[i] = it->second;
		}
		for (auto& t : out.triangles)
			for (auto& v : t)
				v = to[v];
		out.vertices = std::move(merged);
		result.state = untouched && !out.triangles.empty() ? Result::State::Untouched : out.triangles.empty() ? Result::State::Removed : Result::State::Changed;
		return result;
	}
}
