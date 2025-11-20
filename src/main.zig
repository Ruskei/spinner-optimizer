const std = @import("std");
const zigimg = @import("zigimg");

const bg_color = [3]u8{ 173, 173, 173 };
const start_color = [3]u8{ 0, 0, 255 };
const end_color = [3]u8{ 255, 0, 0 };
const boundary_color = [3]u8{ 0, 0, 0 };

const img_width = 500;
const img_height = 500;

const img_min_x: f32 = -10;
const img_min_y: f32 = -10;
const img_max_x: f32 = 10;
const img_max_y: f32 = 10;

const circle_rad: f32 = 2.5;
const circle_offset: f32 = 2.88675134595;
const start_angle = std.math.pi / 2.0;
const third = std.math.pi * 2.0 / 3.0;

const pivot_x_lower: f32 = -5.2;
const pivot_x_upper: f32 = 5.2;
const pivot_y_lower: f32 = -5.2;
const pivot_y_upper: f32 = 5.2;
const pivot_r_lower: f32 = 0;
const pivot_r_upper: f32 = 5.2;
const pivot_search_resolution: f32 = 0.1;

const max_pivot_rot = 10; //radians/sec
const pivot_rot_d = 0.01;

const left_bound_x = -5.2;
const right_bound_x = 5.2;

const dt: f32 = 0.01;
const lifetime: f32 = 1;

const Circle = struct { x: f32, y: f32, r: f32 };

pub fn main() !void {
    var gpa = std.heap.DebugAllocator(.{}).init;
    defer {
        const deinit_status = gpa.deinit();
        if (deinit_status == .leak) {
            @panic("Memory leak detected!");
        }
    }

    const allocator = gpa.allocator();

    var body_circles = std.ArrayList(Circle).init(allocator);
    defer body_circles.deinit();

    try setupBodies(&body_circles);

    const data = try allocator.alloc(u8, 3 * img_width * img_height);
    defer allocator.free(data);
    @memset(data, 255);

    fill(data, img_width, img_height, bg_color);
    renderBoundaries(data, img_width, img_height);

    var timer = try std.time.Timer.start();

    var best_p_x: f32 = 0;
    var best_p_y: f32 = 0;
    var best_p_r: f32 = 0;
    var best_clearance = -std.math.floatMax(f32);

    var pivot_x = pivot_x_lower;
    while (pivot_x <= pivot_x_upper) : (pivot_x += pivot_search_resolution) {
        var pivot_y = pivot_y_lower;
        while (pivot_y <= pivot_y_upper) : (pivot_y += pivot_search_resolution) {
            var pivot_r = pivot_r_lower;
            while (pivot_r <= pivot_r_upper) : (pivot_r += pivot_search_resolution) {
                var t: f32 = 0.0;
                var clearance = std.math.floatMax(f32);
                var prev_pivot_rot: ?f32 = null;
                while (t <= (lifetime + dt)) : (t += dt) {
                    updateBodies(body_circles.items, pivot_x, pivot_y, pivot_r, &prev_pivot_rot, t);
                    clearance = @min(clearance, calculateClearance(body_circles.items));
                }

                if (clearance > best_clearance) {
                    best_clearance = clearance;
                    best_p_x = pivot_x;
                    best_p_y = pivot_y;
                    best_p_r = pivot_r;
                }
            }
        }
    }

    var t: f32 = 0.0;
    var clearance = std.math.floatMax(f32);
    var prev_pivot_rot: ?f32 = null;
    while (t <= (lifetime + dt)) : (t += dt) {
        const c = colorAtTime(t);
        updateBodies(body_circles.items, best_p_x, best_p_y, best_p_r, &prev_pivot_rot, t);
        clearance = @min(clearance, calculateClearance(body_circles.items));
        renderCircles(data, img_width, img_height, body_circles.items, c);
    }

    const sim_duration = timer.lap();

    std.debug.print("Simulation took {d}ms!\n", .{sim_duration / 1_000_000});
    std.debug.print("  clearance: {d}\n", .{clearance});
    std.debug.print("  best_p_x: {d}\n", .{best_p_x});
    std.debug.print("  best_p_y: {d}\n", .{best_p_y});
    std.debug.print("  best_p_r: {d}\n", .{best_p_r});

    var img = try zigimg.Image.fromRawPixels(allocator, img_width, img_height, data, .rgb24);
    defer img.deinit();

    try img.writeToFilePath("out.qoi", .{ .qoi = .{} });
}

fn setupBodies(body_circles: *std.ArrayList(Circle)) !void {
    try body_circles.append(.{ .x = 0, .y = 0, .r = circle_rad });
    try body_circles.append(.{ .x = 0, .y = 0, .r = circle_rad });
    try body_circles.append(.{ .x = 0, .y = 0, .r = circle_rad });
}

fn updateBodies(body_circles: []Circle, pivot_x: f32, pivot_y: f32, pivot_r: f32, prev_pivot_rot: *?f32, time: f32) void {
    var c0 = &body_circles[0];
    var c1 = &body_circles[1];
    var c2 = &body_circles[2];

    const change = time / lifetime * third;

    const pivot_rot_n = findBestPivotAngle(body_circles, pivot_x, pivot_y, pivot_r, prev_pivot_rot.*, time);
    prev_pivot_rot.* = pivot_rot_n;
    const pivot_x_offset = pivot_x + pivot_r * @cos(pivot_rot_n);
    const pivot_y_offset = pivot_y + pivot_r * @sin(pivot_rot_n);

    c0.x = pivot_x_offset + circle_offset * @cos(start_angle + change);
    c0.y = pivot_y_offset + circle_offset * @sin(start_angle + change);

    c1.x = pivot_x_offset + circle_offset * @cos(start_angle + third + change);
    c1.y = pivot_y_offset + circle_offset * @sin(start_angle + third + change);

    c2.x = pivot_x_offset + circle_offset * @cos(start_angle + 2 * third + change);
    c2.y = pivot_y_offset + circle_offset * @sin(start_angle + 2 * third + change);
}

fn findBestPivotAngle(body_circles: []Circle, pivot_x: f32, pivot_y: f32, pivot_r: f32, prev_pivot_rot: ?f32, time: f32) f32 {
    const max_angle_delta = max_pivot_rot * dt;
    const lower_bound = blk: {
        if (prev_pivot_rot) |p| {
            break :blk p - max_angle_delta;
        } else break :blk 0;
    };
    const upper_bound = blk: {
        if (prev_pivot_rot) |p| {
            break :blk p + max_angle_delta;
        } else break :blk (std.math.pi * 2);
    };
    var c0 = &body_circles[0];
    var c1 = &body_circles[1];
    var c2 = &body_circles[2];
    const change = time / lifetime * third;

    var best_clearance = -std.math.floatMax(f32);
    var best_angle: f32 = blk: {
        if (prev_pivot_rot) |p| {
            break :blk p;
        } else break :blk 0;
    };

    var angle = lower_bound;
    while (angle <= upper_bound) : (angle += pivot_rot_d) {
        const pivot_x_offset = pivot_x + pivot_r * @cos(angle);
        const pivot_y_offset = pivot_y + pivot_r * @sin(angle);

        c0.x = pivot_x_offset + circle_offset * @cos(start_angle + change);
        c0.y = pivot_y_offset + circle_offset * @sin(start_angle + change);

        c1.x = pivot_x_offset + circle_offset * @cos(start_angle + third + change);
        c1.y = pivot_y_offset + circle_offset * @sin(start_angle + third + change);

        c2.x = pivot_x_offset + circle_offset * @cos(start_angle + 2 * third + change);
        c2.y = pivot_y_offset + circle_offset * @sin(start_angle + 2 * third + change);

        const c = calculateClearance(body_circles);
        if (c > best_clearance) {
            best_clearance = c;
            best_angle = angle;
        }
    }

    return best_angle;
}

fn calculateClearance(body_circles: []Circle) f32 {
    var clearance: f32 = std.math.floatMax(f32);
    for (body_circles) |circle| {
        const x = circle.x;
        const r = circle.r;

        clearance = @min(clearance, x - r - left_bound_x);
        clearance = @min(clearance, right_bound_x - (x + r));
    }

    return clearance;
}

fn colorAtTime(time: f32) [3]u8 {
    var out = [3]u8{ 0, 0, 0 };
    const f = time / lifetime;
    for (0..3) |i| {
        const s: f32 = @floatFromInt(start_color[i]);
        const e: f32 = @floatFromInt(end_color[i]);
        out[i] = @intFromFloat(@max(@min(255, f * (e - s) + s), 0));
    }

    return out;
}

fn dist(a: [2]f32, b: [2]f32) f32 {
    return @sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]));
}

fn world2Screen(x: f32, y: f32) [2]isize {
    const width_f: f32 = @floatFromInt(img_width);
    const height_f: f32 = @floatFromInt(img_height);
    const x_i: isize = @intFromFloat((x - img_min_x) / (img_max_x - img_min_x) * width_f);
    const y_i: isize = @intFromFloat((y - img_min_y) / (img_max_y - img_min_y) * height_f);
    return [_]isize{ x_i, y_i };
}

fn screen2World(x: isize, y: isize) [2]f32 {
    const width_f: f32 = @floatFromInt(img_width);
    const height_f: f32 = @floatFromInt(img_height);

    const x_f: f32 = @floatFromInt(x);
    const y_f: f32 = @floatFromInt(y);

    const w_x = x_f / width_f * (img_max_x - img_min_x) + img_min_x;
    const w_y = y_f / height_f * (img_max_y - img_min_y) + img_min_y;

    return [_]f32{ w_x, w_y };
}

fn renderCircles(data: []u8, width: usize, height: usize, circles: []Circle, col: [3]u8) void {
    for (circles) |circle| {
        const x = circle.x;
        const y = circle.y;
        const xy = [2]f32{ x, y };
        const r = circle.r;

        const min = world2Screen(x - r, y - r);
        const max = world2Screen(x + r, y + r);
        if (min[0] >= max[0] or min[1] >= max[1]) continue;

        var y2 = min[1];
        while (y2 < max[1]) : (y2 += 1) {
            var x2 = min[0];
            while (x2 < max[0]) : (x2 += 1) {
                const s_pos = screen2World(x2, y2);
                const d = dist(s_pos, xy);
                if (d <= r) {
                    drawPixel(data, width, height, x2, y2, col[0], col[1], col[2]);
                }
            }
        }
    }
}

fn renderBoundaries(data: []u8, width: usize, height: usize) void {
    const left_screen_x = world2Screen(left_bound_x, 0)[0];
    if (left_screen_x >= 0 and left_screen_x < img_width) {
        for (0..height) |y| {
            for (0..@intCast(left_screen_x)) |x| {
                drawPixel(data, width, height, @intCast(x), @intCast(y), boundary_color[0], boundary_color[1], boundary_color[2]);
            }
        }
    }

    const right_screen_x = world2Screen(right_bound_x, 0)[0];
    if (right_screen_x >= 0 and right_screen_x < img_width) {
        for (0..height) |y| {
            for (@intCast(right_screen_x)..img_width) |x| {
                drawPixel(data, width, height, @intCast(x), @intCast(y), boundary_color[0], boundary_color[1], boundary_color[2]);
            }
        }
    }
}

fn drawPixel(data: []u8, width: usize, height: usize, x: isize, y: isize, r: u8, g: u8, b: u8) void {
    if (x < 0 or x >= width) return;
    if (y < 0 or y >= height) return;
    const x_u: usize = @intCast(x);
    const y_u: usize = @intCast(y);
    const idx = 3 * (width * y_u + x_u);
    if (idx < 0 or idx + 2 > data.len) return;
    data[idx] = r;
    data[idx + 1] = g;
    data[idx + 2] = b;
}

fn fill(data: []u8, width: usize, height: usize, color: [3]u8) void {
    for (0..height) |y| {
        for (0..width) |x| {
            const idx = 3 * (width * y + x);
            data[idx] = color[0];
            data[idx + 1] = color[1];
            data[idx + 2] = color[2];
        }
    }
}
