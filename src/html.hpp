#pragma once
// What the reports share.
#include <string>
#include <utility>
#include <vector>

namespace lio_sam_offline {

inline std::string safe(const std::string& text) {
  std::string out;
  for (const char c : text) switch (c) {
      case '&': out += "&amp;"; break;
      case '<': out += "&lt;"; break;
      case '>': out += "&gt;"; break;
      case '"': out += "&quot;"; break;
      case '\n': out += "<br>"; break;
      default: out += c;
    }
  return out;
}

// The values are HTML. Those that are empty are left out.
inline std::string facts(const std::vector<std::pair<std::string, std::string>>& items) {
  std::string out = "<table class=facts>\n";
  for (const auto& [name, value] : items)
    if (!value.empty()) out += "<tr><th>" + name + "</th><td>" + value + "</td></tr>\n";
  return out + "</table>\n";
}

inline constexpr const char* kStyle = R"(
body{font:14px/1.45 system-ui,'Noto Sans',sans-serif;color:#1b1f23;max-width:800px;margin:24px auto;padding:0 16px}
h1{font-size:24px;margin:0 0 4px}h2{font-size:17px;margin:28px 0 8px;border-bottom:1px solid #aab;padding-bottom:3px}
table{border-collapse:collapse;width:100%;margin:8px 0;font-variant-numeric:tabular-nums}
th,td{border-bottom:1px solid #dde;padding:3px 6px;text-align:right;overflow-wrap:anywhere}
thead th{overflow-wrap:normal}th:first-child,td:first-child,.facts td{text-align:left}thead{display:table-header-group}tr{break-inside:avoid}
.facts th{width:32%;font-weight:600}.note{color:#555;font-size:12.5px}.warn{border-left:4px solid #c77700;padding:4px 10px;margin:8px 0}
svg{width:100%;margin-top:4px;border:1px solid #ccd;break-inside:avoid}svg text{font-size:12px;paint-order:stroke;stroke:#fff;stroke-width:3px}
.path{fill:none;stroke:#2563a8;stroke-width:1.6}.start{fill:#1a8f3c}.end{fill:#c62828}.control{fill:#fff;stroke:#111;stroke-width:1.5}
.graph text{stroke:none;fill:#444;font-size:11px}.grid{stroke:#dde;fill:none}.zero{stroke:#889;fill:none}blockquote{margin:8px 0;padding:2px 14px;border-left:4px solid #2563a8}
.check{fill:#fff;stroke:#111;stroke-width:1.5}.other{fill:#777}.error{stroke:#c62828;stroke-width:1.5}.bar{fill:none;stroke:#111;stroke-width:1.5}
.shift{stroke-width:2}.was{fill:none;stroke:#8a9099;stroke-width:1.4}.now{fill:none;stroke:#111;stroke-width:1.4}
.sign td{height:44px;vertical-align:bottom;border-bottom:1px solid #333;width:33%}.sign{border-spacing:20px 0;border-collapse:separate}
@page{margin:16mm}@media print{body{margin:0;max-width:none;font-size:11px}h2,h3,h3+.note{break-after:avoid}}
)";

}  // namespace lio_sam_offline
