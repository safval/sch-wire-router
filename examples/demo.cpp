// demo - route a small hydraulic diagram and render it to an SVG file.
//
//   ./demo [out.svg]
//
// Exit code 0 iff every net routed.
#include "schwire/Router.hpp"

#include <cstdio>
#include <vector>

using namespace schwire;

namespace {

constexpr double kWorldW = 200.0;   // diagram size, world units (say, mm)
constexpr double kWorldH = 140.0;
constexpr double kPitch  = 5.0;     // routing grid pitch

// World y grows upward, SVG y grows downward.
double fy(double y) { return kWorldH - y; }

} // namespace

int main(int argc, char** argv) {
    const char* outPath = argc > 1 ? argv[1] : "demo.svg";

    Router router{Rect{{0, 0}, {kWorldW, kWorldH}}, kPitch};

    struct Comp { const char* name; Rect body; };
    const std::vector<Comp> comps = {
        {"tank",     {{20, 10},  {80, 40}}},
        {"pump",     {{30, 60},  {60, 90}}},
        {"valve",    {{110, 60}, {140, 90}}},
        {"cylinder", {{160, 100},{190, 130}}},
        {"gauge",    {{70, 110}, {90, 130}}},
    };
    for (const Comp& c : comps) router.addComponent(c.body);

    const Segment manual{{90, 10}, {150, 40}};   // hand-drawn any-angle line
    router.addSegment(manual);

    // All pins sit on component edges; all coordinates are on the grid.
    const std::vector<Net> nets = {
        {{50, 40},  {45, 60}},    // tank top     -> pump bottom  (suction)
        {{60, 75},  {110, 75}},   // pump right   -> valve left   (pressure)
        {{140, 75}, {160, 115}},  // valve right  -> cylinder left
        {{125, 60}, {65, 40}},    // valve bottom -> tank top     (return)
        {{80, 110}, {125, 90}},   // gauge bottom -> valve top
    };
    const auto wires = router.routeAll(nets);

    bool allOk = true;
    for (std::size_t i = 0; i < wires.size(); ++i) {
        std::printf("net %zu: %s, %zu corner(s)\n", i,
                    wires[i].ok ? "routed" : "FAILED", wires[i].polyline.size());
        allOk = allOk && wires[i].ok;
    }

    std::FILE* f = std::fopen(outPath, "w");
    if (!f) { std::perror(outPath); return 1; }

    std::fprintf(f,
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"-5 -5 210 150\" "
        "width=\"840\" height=\"600\">\n"
        "<rect x=\"-5\" y=\"-5\" width=\"210\" height=\"150\" fill=\"white\"/>\n");

    // Routing grid, for reference.
    for (double x = 0; x <= kWorldW; x += kPitch)
        std::fprintf(f, "<line x1=\"%g\" y1=\"0\" x2=\"%g\" y2=\"%g\" "
                        "stroke=\"#eeeeee\" stroke-width=\"0.3\"/>\n",
                     x, x, kWorldH);
    for (double y = 0; y <= kWorldH; y += kPitch)
        std::fprintf(f, "<line x1=\"0\" y1=\"%g\" x2=\"%g\" y2=\"%g\" "
                        "stroke=\"#eeeeee\" stroke-width=\"0.3\"/>\n",
                     fy(y), kWorldW, fy(y));

    // Component bodies.
    for (const Comp& c : comps) {
        std::fprintf(f, "<rect x=\"%g\" y=\"%g\" width=\"%g\" height=\"%g\" "
                        "fill=\"#dbe9f6\" stroke=\"#334455\" stroke-width=\"1\"/>\n",
                     c.body.min.x, fy(c.body.max.y), c.body.width(), c.body.height());
        std::fprintf(f, "<text x=\"%g\" y=\"%g\" font-size=\"6\" fill=\"#334455\" "
                        "text-anchor=\"middle\" font-family=\"sans-serif\">%s</text>\n",
                     (c.body.min.x + c.body.max.x) / 2,
                     fy((c.body.min.y + c.body.max.y) / 2) + 2, c.name);
    }

    // The hand-drawn line, dashed.
    std::fprintf(f, "<line x1=\"%g\" y1=\"%g\" x2=\"%g\" y2=\"%g\" stroke=\"#888888\" "
                    "stroke-width=\"1\" stroke-dasharray=\"3 2\"/>\n",
                 manual.a.x, fy(manual.a.y), manual.b.x, fy(manual.b.y));

    // Auto-routed wires, one colour per net, pin dots at the ends.
    static const char* kColors[] = {"#e6194b", "#3cb44b", "#4363d8",
                                    "#f58231", "#911eb4"};
    for (std::size_t i = 0; i < wires.size(); ++i) {
        if (!wires[i].ok) continue;
        const char* col = kColors[i % 5];
        std::fprintf(f, "<polyline fill=\"none\" stroke=\"%s\" "
                        "stroke-width=\"1.2\" points=\"", col);
        for (const Point2& v : wires[i].polyline)
            std::fprintf(f, "%g,%g ", v.x, fy(v.y));
        std::fprintf(f, "\"/>\n");
        for (const Point2* v : {&wires[i].polyline.front(), &wires[i].polyline.back()})
            std::fprintf(f, "<circle cx=\"%g\" cy=\"%g\" r=\"1.6\" fill=\"%s\"/>\n",
                         v->x, fy(v->y), col);
    }

    std::fprintf(f, "</svg>\n");
    std::fclose(f);
    std::printf("wrote %s\n", outPath);
    return allOk ? 0 : 1;
}
