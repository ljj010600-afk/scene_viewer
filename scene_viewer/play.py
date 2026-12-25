"""在 WSL 的 nuplan 环境运行 python play.py。只需改下一行，保留引号。"""

SCENE = "c1bdc33c71e35ebd:following_lane_with_slow_lead"  # 从清单复制选择码，或仅填 16 位 token

BEFORE = 3.0  # 标签前的秒数
AFTER = 12.0  # 标签后的秒数
WIDTH_M = 106  # 地图横向距离，减小可放大
SPEED = 1.0  # 播放倍速
LOOP = True  # 循环播放

import argparse
import shutil
import subprocess
import time
import tempfile
from pathlib import Path

from library import RESULTS


def timestamp_filter(timestamps):
    """Use a balanced expression to look up the exact PTS of each piped frame."""
    def lookup(lo, hi):
        if hi - lo == 1:
            return str(timestamps[lo] - timestamps[0])
        mid = (lo + hi) // 2
        return f"if(lt(N,{mid}),{lookup(lo, mid)},{lookup(mid, hi)})"

    return f"settb=1/1000000,setpts='{lookup(0, len(timestamps))}'"


def save_video(film, output, progress=print):
    """Render H.264 using installed Linux ffmpeg or Windows ffmpeg through WSL."""
    import cv2
    import numpy as np

    executable = shutil.which("ffmpeg") or shutil.which("ffmpeg.exe")
    if not executable:
        raise FileNotFoundError("未找到 ffmpeg，仍可用默认模式直接播放。")
    output = Path(output).resolve()
    if output.suffix.lower() != ".mp4":
        raise ValueError("请使用 .mp4 文件名。")
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists():
        raise FileExistsError(f"已有同名文件，请换名导出。{output}")
    target = str(output)
    if executable.endswith(".exe"):
        target = subprocess.check_output(["wslpath", "-w", target], text=True).strip()
    cmd = [
        executable,
        "-nostdin",
        "-hide_banner",
        "-loglevel",
        "error",
        "-n",
        "-f",
        "mjpeg",
        "-framerate",
        "20",
        "-i",
        "pipe:0",
        "-an",
        "-fps_mode", "passthrough",
        "-enc_time_base", "1:1000000",
        "-video_track_timescale", "1000000",
        "-bf", "0",
        "-c:v",
        "libx264",
        "-threads",
        "4",
        "-preset",
        "veryfast",
        "-crf",
        "16",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        target,
    ]
    # A file avoids command-line length limits on Windows for 60-second clips.
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        script = Path(tmp) / "times.txt"
        script.write_text(timestamp_filter(film.timestamps))
        path = str(script)
        if executable.endswith(".exe"):
            path = subprocess.check_output(["wslpath", "-w", path], text=True).strip()
        cmd[-1:-1] = ["-/filter:v", path] if executable.endswith(".exe") else ["-vf", script.read_text()]
        proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
        try:
            for i in range(film.n):
                im = np.asarray(film.frame(i))
                ok, jpeg = cv2.imencode(
                    ".jpg", cv2.cvtColor(im, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 97]
                )
                if not ok:
                    raise RuntimeError("视频帧编码失败")
                proc.stdin.write(jpeg.tobytes())
                if i % 10 == 0:
                    progress(f"Exporting MP4   {i+1}/{film.n}")
        finally:
            proc.stdin.close()
            code = proc.wait()
    if code or not output.is_file():
        raise RuntimeError("ffmpeg 导出失败，请检查文件路径和输出信息。")
    print(f"视频已保存至 {output}", flush=True)


def output_name(film):
    return (
        RESULTS
        / "videos"
        / f"{film.scene.scenario_type}_{film.row['token']}_{time.strftime('%Y%m%d_%H%M%S')}.mp4"
    )


def popup(factory, speed, autoclose=False):
    """WSLg window. Advance using log timestamps rather than relying on render time."""
    import tkinter as tk
    from tkinter import messagebox
    from PIL import Image, ImageTk
    from bisect import bisect_right

    root = tk.Tk()
    root.title("nuPlan Mini  |  Scene viewer")
    root.configure(bg="#ffffff")
    size = min(
        1536, int(root.winfo_screenwidth() * 0.87), int((root.winfo_screenheight() - 135) * 16 / 9)
    )
    root.geometry(f"{size}x{int(size*9/16)+82}")
    root.minsize(680, 460)
    footer = tk.Frame(root, bg="#ffffff")
    footer.pack(side="bottom", fill="x", padx=12, pady=6)
    screen = tk.Label(root, bg="#ffffff", fg="#007873", font=("Helvetica", 18), bd=0)
    screen.pack(fill="both", expand=True)

    def progress(msg):
        screen.configure(text=msg)
        root.update_idletasks()
        root.update()

    progress("nuPlan Mini    /    Loading scene ...")
    try:
        film = factory(progress)
    except Exception as exc:
        messagebox.showerror("nuPlan", str(exc))
        root.destroy()
        raise
    root.title(f"nuPlan Mini   |   {film.scene.scenario_type}   |   {film.row['token']}")
    screen.configure(text="")
    bar = tk.Canvas(footer, height=23, bg="#ffffff", highlightthickness=0)
    bar.pack(fill="x")
    status = tk.StringVar()
    speed_var = tk.StringVar(value=f"{speed:g}x")
    state = dict(i=0, run=True, last=-1, zero=time.monotonic(), busy=False, drag=False)

    def reset():
        state["zero"] = time.monotonic() - film.times[state["i"]] / float(speed_var.get()[:-1])
        pause.config(text="Pause" if state["run"] else "Play")

    def jump(i, play=False):
        state.update(i=max(0, min(int(i), film.n - 1)), run=play, last=-1)
        reset()

    def toggle(event=None):
        if not state["busy"]:
            jump(0 if state["i"] == film.n - 1 else state["i"], not state["run"])

    def seek(event):
        if not state["busy"]:
            fraction = (event.x - 8) / max(1, bar.winfo_width() - 16)
            jump(abs(film.fractions - fraction).argmin())

    def export():
        if state["busy"]:
            return
        state.update(busy=True, run=False)
        reset()
        file = output_name(film)

        def report(msg):
            status.set(msg)
            root.update()

        try:
            save_video(film, file, report)
            messagebox.showinfo("MP4 saved", str(file))
        except Exception as exc:
            messagebox.showerror("MP4 export", str(exc))
        finally:
            state.update(busy=False, last=-1)
            reset()

    def btn(label, fn):
        b = tk.Button(
            footer,
            text=label,
            command=fn,
            bg="#21374e",
            fg="white",
            relief="flat",
            bd=0,
            activebackground="#007873", activeforeground="white",
            padx=13,
            pady=6,
            font=("Helvetica", 11),
        )
        b.pack(side="left", padx=3)
        return b

    pause = btn("Pause", toggle)
    btn("Prev", lambda: jump(state["i"] - 1))
    btn("Next", lambda: jump(state["i"] + 1))
    btn("Tag", lambda: jump(film.tag_index))
    speeds = tk.OptionMenu(
        footer, speed_var, "0.25x", "0.5x", "1x", "1.5x", "2x", command=lambda x: reset()
    )
    speeds.configure(bg="#21374e", fg="white", highlightthickness=0, bd=0)
    speeds.pack(side="left", padx=3)
    btn("Save MP4", export)
    tk.Label(footer, textvariable=status, bg="#ffffff", fg="#192a3c", font=("Helvetica", 11)).pack(
        side="right", padx=8
    )
    bar.bind("<Button-1>", seek)
    bar.bind("<B1-Motion>", seek)
    screen.bind("<Button-1>", toggle)
    root.bind("<space>", toggle)
    root.bind("<Left>", lambda e: jump(state["i"] - 1))
    root.bind("<Right>", lambda e: jump(state["i"] + 1))
    root.bind("<Escape>", lambda e: root.destroy() if not state["busy"] else None)
    root.protocol("WM_DELETE_WINDOW", lambda: root.destroy() if not state["busy"] else None)

    def update():
        if not state["busy"]:
            if state["run"]:
                now = (time.monotonic() - state["zero"]) * float(speed_var.get()[:-1])
                if now >= film.duration:
                    jump(0, True) if LOOP else jump(film.n - 1)
                else:
                    state["i"] = max(0, bisect_right(film.times, now) - 1)
            i = state["i"]
            w = min(screen.winfo_width(), int(screen.winfo_height() * 16 / 9))
            if w > 20 and (i, w) != state["last"]:
                im = film.frame(i).resize((w, int(w * 9 / 16)), Image.Resampling.BILINEAR)
                screen.photo = ImageTk.PhotoImage(im)
                screen.config(image=screen.photo)
                state["last"] = (i, w)
                status.set(
                    f"{film.times[i]:05.2f} s    /    {film.duration:.2f} s      {i+1} / {film.n}"
                )
                bar.delete("all")
                right = bar.winfo_width() - 8
                x = 8 + (right - 8) * film.fractions[i]
                bar.create_line(8, 11, right, 11, fill="#c6d2de", width=4)
                bar.create_line(8, 11, x, 11, fill="#007873", width=4)
                bar.create_oval(x - 6, 5, x + 6, 17, fill="#007873", outline="")
        root.after(12, update)

    root.update_idletasks()
    reset()
    update()
    if autoclose:

        def verify():
            assert state["i"] > 0 and screen.photo.width() > 100
            toggle()
            jump(5)
            update_frame = film.frame(state["i"])
            assert update_frame.size == (1920, 1080)
            print("WSLg OK", state["i"], screen.photo.width(), flush=True)
            root.destroy()

        root.after(950, verify)
    root.mainloop()


def main():
    p = argparse.ArgumentParser(description="nuPlan Mini 俯视视频回放")
    p.add_argument("scene", nargs="?", default=SCENE, help="token 或 token:官方分类名")
    p.add_argument("--before", type=float, default=BEFORE)
    p.add_argument("--after", type=float, default=AFTER)
    p.add_argument("--width", type=float, default=WIDTH_M)
    p.add_argument("--speed", type=float, default=SPEED)
    p.add_argument("--mp4", nargs="?", const=True, help="直接导出 MP4，可指定输出路径")
    p.add_argument("--check-window", action="store_true", help=argparse.SUPPRESS)
    args = p.parse_args()
    if not 40 <= args.width <= 300 or not 0 < args.speed <= 5:
        p.error("视野须在 40 至 300 米之间，播放速度须大于 0 且不超过 5。")
    token, _, tag = args.scene.strip().partition(":")

    def factory(progress):
        from render import Film

        return Film(token, tag, args.before, args.after, args.width, progress)

    if args.mp4:
        film = factory(print)
        save_video(film, output_name(film) if args.mp4 is True else args.mp4)
    else:
        popup(factory, args.speed, args.check_window)


if __name__ == "__main__":
    main()
