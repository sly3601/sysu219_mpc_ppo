// Independent Linux/X11 monitor with no control-thread hooks.
#include "FootLoadMonitor.hpp"

#include <X11/Xft/Xft.h>
#include <X11/Xatom.h>
#include <X11/Xutil.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <dirent.h>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <optional>
#include <poll.h>
#include <sched.h>
#include <sstream>
#include <string>
#include <string_view>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unordered_map>
#include <unistd.h>

namespace cpu_monitor {
using Ticks = unsigned long long;
using Clock = std::chrono::steady_clock;

struct Process {
  int parent = 0;
  char state = 0;
  Ticks ticks = 0;
  Ticks started = 0;
  bool project = false;
  bool related = false;
  Clock::time_point sampled{};
};

// /proc/PID/stat's comm can contain spaces and parentheses.
bool parseProcess(const std::string& line, Process& result) {
  const auto end = line.rfind(')');
  if (end == std::string::npos) return false;
  std::istringstream fields(line.substr(end + 1));
  if (!(fields >> result.state >> result.parent)) return false;
  std::string ignored;
  for (int field = 5; field <= 13; ++field) {
    if (!(fields >> ignored)) return false;
  }
  Ticks user = 0, system = 0;
  if (!(fields >> user >> system)) return false;
  for (int field = 16; field <= 21; ++field) {
    if (!(fields >> ignored)) return false;
  }
  if (!(fields >> result.started)) return false;
  // utime/stime already include all threads. Do not add children's cumulative times.
  result.ticks = user + system;
  return true;
}

bool readProcess(int pid, Process& result) {
  const auto before = Clock::now();
  std::ifstream file("/proc/" + std::to_string(pid) + "/stat");
  std::string line;
  if (!std::getline(file, line) || !parseProcess(line, result)) return false;
  result.sampled = before + (Clock::now() - before) / 2;
  return true;
}

struct System {
  Ticks total = 0;
  Ticks busy = 0;
  Clock::time_point sampled{};
};

bool readSystem(System& result) {
  result = System{};
  const auto before = Clock::now();
  std::ifstream file("/proc/stat");
  std::string name;
  std::array<Ticks, 8> fields{};
  if (!(file >> name) || name != "cpu") return false;
  // guest/guest_nice are already included in user/nice: count only the first 8.
  for (auto& value : fields) {
    if (!(file >> value)) return false;
    result.total += value;
  }
  // Sum busy counters directly; iowait can decrease and is not execution time.
  result.busy = fields[0] + fields[1] + fields[2] + fields[5] + fields[6] + fields[7];
  result.sampled = before + (Clock::now() - before) / 2;
  return true;
}

double percentage(double used, double total) {
  return total > 0 ? std::clamp(100.0 * used / total, 0.0, 100.0) : 0.0;
}

int colorIndex(double percent) {
  if (percent < 0) return 3;  // Neutral text when there is no valid measurement.
  return percent > 75.0 ? 2 : (percent >= 40.0 ? 1 : 0);
}

bool containsWorkspacePath(const std::string& text, const std::string& workspace) {
  std::size_t pos = 0;
  while ((pos = text.find(workspace, pos)) != std::string::npos) {
    // Avoid matching another workspace with the same prefix or embedded strings.
    const bool left = pos == 0 || text[pos - 1] == '\0' || text[pos - 1] == ' ' ||
                      text[pos - 1] == '=';
    const auto end = pos + workspace.size();
    const bool right = end == text.size() || text[end] == '/' || text[end] == '\0';
    if (left && right) return true;
    pos = end;
  }
  return false;
}

bool workspaceProcess(int pid, const std::string& workspace) {
  const auto base = "/proc/" + std::to_string(pid);
  std::array<char, 4096> executable{};
  const auto size = readlink((base + "/exe").c_str(), executable.data(), executable.size());
  if (size > 0 && containsWorkspacePath(std::string(executable.data(), size), workspace)) {
    return true;
  }
  std::ifstream cmdline(base + "/cmdline", std::ios::binary);
  std::string command((std::istreambuf_iterator<char>(cmdline)), {});
  if (containsWorkspacePath(command, workspace)) return true;
  // Finds plugins hosted by system executables (e.g. gazebo/ros2_control_node).
  std::ifstream maps(base + "/maps");
  std::string line;
  while (std::getline(maps, line)) {
    if (containsWorkspacePath(line, workspace)) return true;
  }
  return false;
}

using Processes = std::unordered_map<int, Process>;

void markRelated(Processes& processes, int launch_pid, int monitor_pid) {
  for (auto& entry : processes) {
    entry.second.related = entry.second.project || entry.first == launch_pid;
  }
  // Includes launch children, and children of independently started workspace nodes.
  bool changed;
  do {
    changed = false;
    for (auto& entry : processes) {
      auto parent = processes.find(entry.second.parent);
      if (!entry.second.related && parent != processes.end() && parent->second.related) {
        entry.second.related = true;
        changed = true;
      }
    }
  } while (changed);
  // The measurement tool itself is not part of the project's CPU figure.
  processes.erase(monitor_pid);
}

class Sampler {
 public:
  Sampler(std::string workspace, int launch_pid)
      : workspace_(std::move(workspace)), launch_pid_(launch_pid) {}

  bool sample(double& total_percent, double& project_percent) {
    // Discover ownership first. Reading cmdline/maps must not sit between the
    // system CPU snapshot and the project's CPU snapshot.
    Processes current;
    DIR* directory = opendir("/proc");
    if (!directory) return false;
    const auto now = Clock::now();
    const bool refresh = now >= next_discovery_;
    while (auto* entry = readdir(directory)) {
      char* end = nullptr;
      const long number = std::strtol(entry->d_name, &end, 10);
      if (number <= 0 || *end != '\0') continue;
      const int pid = static_cast<int>(number);
      Process process;
      if (!readProcess(pid, process)) continue;
      // Descendants can have another UID; still collect their stat, but skip maps.
      struct stat info{};
      const auto base = "/proc/" + std::to_string(pid);
      const bool same_user = stat(base.c_str(), &info) == 0 && info.st_uid == getuid();
      const auto previous = previous_.find(pid);
      const bool same_process = previous != previous_.end() &&
                                previous->second.started == process.started;
      if (same_user) {
        process.project = (!refresh && same_process) ? previous->second.project :
                          workspaceProcess(pid, workspace_);
      }
      // Retain descendants which outlive their parent; reset on PID reuse.
      if (same_process && previous->second.related) process.project = true;
      current.emplace(pid, process);
    }
    closedir(directory);
    if (refresh) next_discovery_ = now + std::chrono::seconds(5);
    markRelated(current, launch_pid_, getpid());

    // Keep the counter acquisition pass short and bracket it with system reads.
    System before, after;
    if (!readSystem(before)) return false;
    for (auto entry = current.begin(); entry != current.end();) {
      if (!entry->second.related) {
        ++entry;
        continue;
      }
      Process measured;
      if (!readProcess(entry->first, measured) || measured.started != entry->second.started) {
        entry = current.erase(entry);
        continue;
      }
      entry->second.ticks = measured.ticks;
      entry->second.sampled = measured.sampled;
      ++entry;
    }
    if (!readSystem(after)) return false;
    if (after.total < before.total || after.busy < before.busy) return false;
    System system;
    system.total = before.total + (after.total - before.total) / 2;
    system.busy = before.busy + (after.busy - before.busy) / 2;
    system.sampled = before.sampled + (after.sampled - before.sampled) / 2;
    const double seconds = std::chrono::duration<double>(
        system.sampled - previous_system_.sampled).count();
    double used = 0;
    bool valid = true;
    for (const auto& entry : current) {
      if (!entry.second.related) continue;
      const auto old = previous_.find(entry.first);
      if (old != previous_.end() && old->second.started == entry.second.started) {
        const double process_seconds = std::chrono::duration<double>(
            entry.second.sampled - old->second.sampled).count();
        if (process_seconds <= 0 || entry.second.ticks < old->second.ticks) {
          valid = false;
          continue;
        }
        // Normalize each process's actual reading interval to the system interval.
        // This prevents a late read from being counted as extra CPU usage.
        used += static_cast<double>(entry.second.ticks - old->second.ticks) *
                seconds / process_seconds;
      }
      // Newly observed processes need a baseline. Never add lifetime CPU time
      // to a single interval; count their delta from the next sample onward.
    }
    if (initialized_ && seconds > 0 && system.total > previous_system_.total &&
        system.busy >= previous_system_.busy) {
      const auto elapsed = system.total - previous_system_.total;
      const auto busy = system.busy - previous_system_.busy;
      const double capture_seconds = std::chrono::duration<double>(
          after.sampled - before.sampled).count();
      if (!valid || busy > elapsed || capture_seconds > seconds * 0.05) {
        // E.g. prolonged descheduling of this low-priority monitor during reads.
        total_percent = project_percent = -2.0;
      } else {
        total_percent = percentage(busy, elapsed);
        // /proc counters are not an atomic snapshot and have tick granularity.
        // Reject an inconsistent project sample instead of fabricating a capped value.
        project_percent = used > static_cast<double>(busy) + 1e-6 ?
                          -2.0 : percentage(used, elapsed);
      }
    } else {
      total_percent = project_percent = -1.0;
    }
    previous_system_ = system;
    previous_ = std::move(current);
    initialized_ = true;
    return true;
  }

 private:
  std::string workspace_;
  int launch_pid_;
  Processes previous_;
  System previous_system_;
  Clock::time_point next_discovery_{};
  bool initialized_ = false;
};

volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }

constexpr int kWidth = 290;
constexpr int kHeight = 182;
constexpr int kForceTop = 71;
constexpr double kForceFullScale = 400.0;
constexpr std::array<const char*, 9> kForceColors{
    "#d9eee8", "#a9dbd0", "#6bc6b3", "#3eab91", "#c2b554",
    "#dcaa51", "#e48c49", "#d96040", "#b43733"};
using ForcePalette = std::array<XftColor, kForceColors.size()>;

void drawText(XftDraw* draw, const XftColor& color, XftFont* font,
              int x, int y, std::string_view text, bool right_aligned = false) {
  const auto* bytes = reinterpret_cast<const FcChar8*>(text.data());
  if (right_aligned) {
    XGlyphInfo extents{};
    XftTextExtentsUtf8(XftDrawDisplay(draw), font, bytes, text.size(), &extents);
    x -= extents.xOff;
  }
  XftDrawStringUtf8(draw, &color, font, x, y, bytes, text.size());
}

void drawFootLoads(Display* display, Window window, GC gc, XftDraw* draw, XftFont* font,
                   const XftColor& ink, const XftColor& muted, const XftColor& track,
                   const XftColor& downward, const ForcePalette& palette,
                   const std::array<double, 4>& loads) {
  XClearArea(display, window, 0, kForceTop, kWidth, kHeight - kForceTop, False);
  XSetForeground(display, gc, track.pixel);
  XDrawLine(display, window, gc, 12, kForceTop + 1, kWidth - 12, kForceTop + 1);
  drawText(draw, ink, font, 12, 93, "竖直力 Fz（N）");
  char scale[32];
  std::snprintf(scale, sizeof(scale), "满格 ±%.0f", kForceFullScale);
  drawText(draw, muted, font, kWidth - 12, 93, scale, true);

  // Simplified top view with the nose up. The pads and the four bars share a scale.
  XSetForeground(display, gc, track.pixel);
  XFillRectangle(display, window, gc, 39, 121, 32, 42);
  XSetForeground(display, gc, muted.pixel);
  XDrawRectangle(display, window, gc, 39, 121, 32, 42);
  XPoint nose[]{{47, 121}, {55, 107}, {63, 121}};
  XFillPolygon(display, window, gc, nose, 3, Convex, CoordModeOrigin);
  XDrawLine(display, window, gc, 39, 124, 23, 119);
  XDrawLine(display, window, gc, 71, 124, 87, 119);
  XDrawLine(display, window, gc, 39, 160, 23, 165);
  XDrawLine(display, window, gc, 71, 160, 87, 165);

  constexpr std::array<int, 4> indices{1, 0, 3, 2};  // FR, FL, RR, RL sensor order.
  constexpr std::array<const char*, 4> labels{"左前", "右前", "左后", "右后"};
  constexpr std::array<int, 4> pad_x{23, 87, 23, 87};
  constexpr std::array<int, 4> pad_y{119, 119, 165, 165};
  constexpr int bar_x = 154, bar_width = 77, bar_height = 8;
  for (std::size_t row = 0; row < indices.size(); ++row) {
    const auto value = loads[indices[row]];
    const bool valid = std::isfinite(value);
    const double ratio = valid ? std::min(std::abs(value) / kForceFullScale, 1.0) : 0.0;
    const auto color_index = static_cast<std::size_t>(std::lround(ratio * (palette.size() - 1)));
    const auto& color = !valid ? track : (value < 0.0 ? downward : palette[color_index]);
    const int bar_y = 109 + 19 * static_cast<int>(row);
    XSetForeground(display, gc, track.pixel);
    XFillRectangle(display, window, gc, bar_x, bar_y, bar_width, bar_height);
    XSetForeground(display, gc, color.pixel);
    const auto fill = static_cast<unsigned>(std::lround(ratio * bar_width));
    if (fill > 0) XFillRectangle(display, window, gc, bar_x, bar_y, fill, bar_height);
    XFillArc(display, window, gc, pad_x[row] - 8, pad_y[row] - 8, 16, 16, 0, 360 * 64);
    XSetForeground(display, gc, muted.pixel);
    XDrawArc(display, window, gc, pad_x[row] - 8, pad_y[row] - 8, 16, 16, 0, 360 * 64);
    drawText(draw, ink, font, 114, bar_y + 9, labels[row]);
    char reading[32];
    if (!valid) std::snprintf(reading, sizeof(reading), "—");
    else if (value >= 10000.0) std::snprintf(reading, sizeof(reading), "≥10k");
    else if (value <= -10000.0) std::snprintf(reading, sizeof(reading), "≤−10k");
    else std::snprintf(reading, sizeof(reading), "%ld", std::lround(value));
    drawText(draw, valid ? ink : muted, font, kWidth - 12, bar_y + 9, reading, true);
  }
}

int runWindow(const std::string& workspace, int launch_pid) {
  Process launch;
  if (launch_pid > 0 && !readProcess(launch_pid, launch)) return 0;
  // These calls affect only this process, never the launch process or controller.
  setpriority(PRIO_PROCESS, 0, 19);
  sched_param priority{};
  sched_setscheduler(0, SCHED_IDLE, &priority);
  Display* display = XOpenDisplay(nullptr);
  if (!display) {
    std::cerr << "处理器监视：无法连接图形桌面，监视窗口已跳过。\n";
    return 0;
  }
  const int screen = DefaultScreen(display);
  XftFont* font = XftFontOpenName(display, screen, "Noto Sans CJK SC:lang=zh-cn:pixelsize=16");
  if (!font) {
    std::cerr << "处理器监视：无法加载中文字体，监视窗口已跳过。\n";
    XCloseDisplay(display);
    return 0;
  }
  const Window root = RootWindow(display, screen);
  const Window window = XCreateSimpleWindow(display, root,
      std::max(0, DisplayWidth(display, screen) - kWidth - 32), 64,
      kWidth, kHeight, 0, 0, WhitePixel(display, screen));
  const auto atom = [display](const char* name) { return XInternAtom(display, name, False); };
  const std::string title = "处理器与足底力";
  const Atom utf8 = atom("UTF8_STRING");
  XChangeProperty(display, window, atom("_NET_WM_NAME"), utf8, 8, PropModeReplace,
                  reinterpret_cast<const unsigned char*>(title.data()), title.size());
  // Borderless, fixed-size, always above ordinary windows, with no focus stealing.
  const std::array<unsigned long, 5> motif{2, 0, 0, 0, 0};
  XChangeProperty(display, window, atom("_MOTIF_WM_HINTS"), atom("_MOTIF_WM_HINTS"),
                  32, PropModeReplace, reinterpret_cast<const unsigned char*>(motif.data()), 5);
  const std::array<Atom, 2> states{atom("_NET_WM_STATE_ABOVE"), atom("_NET_WM_STATE_SKIP_TASKBAR")};
  XChangeProperty(display, window, atom("_NET_WM_STATE"), XA_ATOM, 32, PropModeReplace,
                  reinterpret_cast<const unsigned char*>(states.data()), states.size());
  XSizeHints size{};
  size.flags = PPosition | PMinSize | PMaxSize;
  size.x = std::max(0, DisplayWidth(display, screen) - kWidth - 32);
  size.y = 64;
  size.min_width = size.max_width = kWidth;
  size.min_height = size.max_height = kHeight;
  XSetWMNormalHints(display, window, &size);
  XWMHints hints{};
  hints.flags = InputHint;
  hints.input = False;
  XSetWMHints(display, window, &hints);
  Atom close = atom("WM_DELETE_WINDOW");
  XSetWMProtocols(display, window, &close, 1);
  XSelectInput(display, window, ExposureMask | StructureNotifyMask);
  const GC gc = XCreateGC(display, window, 0, nullptr);
  XftDraw* draw = XftDrawCreate(display, window, DefaultVisual(display, screen),
                              DefaultColormap(display, screen));
  std::array<XftColor, 4> colors{};
  const std::array<const char*, 4> names{"#16803a", "#155ac6", "#d02020", "#555555"};
  for (std::size_t i = 0; i < colors.size(); ++i) {
    XftColorAllocName(display, DefaultVisual(display, screen), DefaultColormap(display, screen),
                     names[i], &colors[i]);
  }
  XftColor ink{}, track{};
  XftColorAllocName(display, DefaultVisual(display, screen), DefaultColormap(display, screen),
                   "#243139", &ink);
  XftColorAllocName(display, DefaultVisual(display, screen), DefaultColormap(display, screen),
                   "#e2e7ea", &track);
  ForcePalette force_palette{};
  for (std::size_t i = 0; i < force_palette.size(); ++i) {
    XftColorAllocName(display, DefaultVisual(display, screen), DefaultColormap(display, screen),
                     kForceColors[i], &force_palette[i]);
  }
  XMapWindow(display, window);
  std::optional<FootLoadMonitor> foot_monitor;
  try {
    foot_monitor.emplace("base");
  } catch (const std::exception& error) {
    std::cerr << "足底力监视初始化失败：" << error.what() << '\n';
  }
  std::array<double, 4> loads{};
  loads.fill(std::numeric_limits<double>::quiet_NaN());
  Sampler sampler(workspace, launch_pid);
  const bool watch_parent = launch_pid > 0;
  double total = -1, project = -1;
  sampler.sample(total, project);
  auto next_cpu = Clock::now() + std::chrono::seconds(1);
  auto next_force = Clock::now();
  bool repaint_cpu = true, repaint_force = true;
  while (running) {
    while (XPending(display)) {
      XEvent event{};
      XNextEvent(display, &event);
      if (event.type == Expose) repaint_cpu = repaint_force = true;
      if (event.type == ClientMessage && static_cast<Atom>(event.xclient.data.l[0]) == close) {
        running = 0;
      }
    }
    if (!running) break;
    const auto now = Clock::now();
    if (now >= next_cpu) {
      Process parent;
      if (watch_parent && (!readProcess(launch_pid, parent) || parent.started != launch.started ||
                           parent.state == 'Z')) break;
      if (!sampler.sample(total, project)) total = project = -1;
      next_cpu = Clock::now() + std::chrono::seconds(1);
      repaint_cpu = true;
    }
    if (foot_monitor && now >= next_force) {
      try {
        loads = foot_monitor->sample();
      } catch (const std::exception& error) {
        std::cerr << "足底力监视已停止：" << error.what() << '\n';
        foot_monitor.reset();
        loads.fill(std::numeric_limits<double>::quiet_NaN());
      }
      next_force = Clock::now() + std::chrono::milliseconds(100);
      repaint_force = true;
    }
    if (repaint_cpu) {
      XClearArea(display, window, 0, 0, kWidth, kForceTop, False);
      const std::array<double, 2> values{total, project};
      const std::array<const char*, 2> labels{"总处理器占用率：", "工程处理器占用率："};
      for (int row = 0; row < 2; ++row) {
        char value[32];
        if (values[row] == -2.0) std::snprintf(value, sizeof(value), "采样不同步");
        else if (values[row] < 0) std::snprintf(value, sizeof(value), "采样中");
        else std::snprintf(value, sizeof(value), "%.1f%%", values[row]);
        char text[96];
        std::snprintf(text, sizeof(text), "%s%s", labels[row], value);
        drawText(draw, colors[colorIndex(values[row])], font, 12, 29 + row * 30, text);
      }
    }
    if (repaint_force) {
      drawFootLoads(display, window, gc, draw, font, ink, colors.back(), track, colors[1],
                    force_palette, loads);
    }
    if (repaint_cpu || repaint_force) {
      XFlush(display);
      repaint_cpu = repaint_force = false;
    }
    const auto wake = foot_monitor ? std::min(next_cpu, next_force) : next_cpu;
    const auto wait = std::chrono::ceil<std::chrono::milliseconds>(wake - Clock::now());
    pollfd descriptor{ConnectionNumber(display), POLLIN, 0};
    poll(&descriptor, 1, std::max(0, static_cast<int>(wait.count())));
  }
  for (auto& color : colors) {
    XftColorFree(display, DefaultVisual(display, screen), DefaultColormap(display, screen), &color);
  }
  for (auto& color : force_palette) {
    XftColorFree(display, DefaultVisual(display, screen), DefaultColormap(display, screen), &color);
  }
  XftColorFree(display, DefaultVisual(display, screen), DefaultColormap(display, screen), &track);
  XftColorFree(display, DefaultVisual(display, screen), DefaultColormap(display, screen), &ink);
  XFreeGC(display, gc);
  XftDrawDestroy(draw);
  XftFontClose(display, font);
  XDestroyWindow(display, window);
  XCloseDisplay(display);
  return 0;
}
}  // namespace cpu_monitor

#ifndef SYSU219_CPU_MONITOR_TEST
int main(int argc, char** argv) {
  std::string workspace;
  int launch_pid = 0;
  for (int i = 1; i < argc; ++i) {
    const std::string option = argv[i];
    if (option == "--workspace" && i + 1 < argc) workspace = argv[++i];
    else if (option == "--launch-pid" && i + 1 < argc) launch_pid = std::atoi(argv[++i]);
    else {
      std::cerr << "用法：sysu219_cpu_monitor --workspace 工作空间路径 [--launch-pid 启动进程号]\n";
      return 1;
    }
  }
  std::error_code error;
  const auto root = std::filesystem::canonical(workspace, error);
  if (workspace.empty() || error || root == "/") {
    std::cerr << "处理器监视：请指定有效的工作空间路径。\n";
    return 1;
  }
  std::signal(SIGINT, cpu_monitor::stop);
  std::signal(SIGTERM, cpu_monitor::stop);
  return cpu_monitor::runWindow(root.string(), launch_pid);
}
#endif
