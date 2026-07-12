import sensor, time


class CalibUVOnly():
    BLUE_THRESHOLD_WIDE = (0, 100, -128, 127, -128, -15)
    BLUE_THRESHOLD_STABLE = (15, 80, -20, 60, -128, -30)

    MIN_PIXELS = 60
    MIN_W = 5
    MIN_H = 5

    def __init__(self):
        self.frame_count = 0

    def init_camera(self):
        sensor.reset()
        sensor.set_pixformat(sensor.RGB565)
        sensor.set_framesize(sensor.QQVGA)
        sensor.skip_frames(n=2000)

        # 先用自动增益/白平衡，保证容易看到蓝色块
        sensor.set_auto_gain(True)
        sensor.set_auto_whitebal(True)

    def valid_blob(self, b):
        if b[4] < self.MIN_PIXELS:
            return False
        if b[2] < self.MIN_W or b[3] < self.MIN_H:
            return False
        return True

    def find_best(self, img, threshold, name):
        blobs = img.find_blobs(
            [threshold],
            x_stride=8,
            y_stride=8,
            pixels_threshold=20,
            area_threshold=20
        )

        best = None
        best_pixels = 0

        for b in blobs:
            if not self.valid_blob(b):
                continue

            if b[4] > best_pixels:
                best = b
                best_pixels = b[4]

        return best, name

    def run_once(self):
        self.frame_count += 1

        img = sensor.snapshot()

        b1, n1 = self.find_best(img, self.BLUE_THRESHOLD_WIDE, "WIDE")
        b2, n2 = self.find_best(img, self.BLUE_THRESHOLD_STABLE, "STABLE")

        best = None
        name = "NONE"

        if b1 and b2:
            if b1[4] >= b2[4]:
                best = b1
                name = n1
            else:
                best = b2
                name = n2
        elif b1:
            best = b1
            name = n1
        elif b2:
            best = b2
            name = n2

        if best:
            img.draw_rectangle(best.rect(), color=(255, 255, 255))
            img.draw_cross(best[5], best[6], size=2, color=(255, 0, 0))

            print(
                "CALIB_UV",
                "u=", best[5],
                "v=", best[6],
                "w=", best[2],
                "h=", best[3],
                "pixels=", best[4],
                "threshold=", name
            )
        else:
            if self.frame_count % 10 == 0:
                print("NO_BLUE")

        time.sleep_ms(200)


app = CalibUVOnly()
app.init_camera()

print("CALIB_UV_ONLY_STARTED")
print("This script only prints blue block pixel coordinate. It does NOT move the arm.")

while True:
    app.run_once()
