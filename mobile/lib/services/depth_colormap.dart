import 'dart:typed_data';

import 'package:image/image.dart' as img;

class DepthPixels {
  DepthPixels(this.width, this.height, this.rgba, this.near, this.far);

  final int width;
  final int height;
  final Uint8List rgba;

  /// 色分けに使った範囲[m]。
  final double near;
  final double far;
}

/// 深度[m]を、近いほど赤・遠いほど青の色にする。深度の無い画素は黒。
(int, int, int) depthColor(double meters, double near, double far) {
  if (meters <= 0) return (0, 0, 0);
  final t = ((meters - near) / (far - near)).clamp(0.0, 1.0);
  final hue = 240.0 * t;
  final x = 1 - ((hue / 60) % 2 - 1).abs();
  final (r, g, b) = switch (hue ~/ 60) {
    0 => (1.0, x, 0.0),
    1 => (x, 1.0, 0.0),
    2 => (0.0, 1.0, x),
    _ => (0.0, x, 1.0),
  };
  return ((r * 255).round(), (g * 255).round(), (b * 255).round());
}

/// ROSのcompressedトランスポートの深度(16ビット・mm単位のPNG)を、表示用のRGBAにする。
/// 色の範囲は写っている深度の2〜98パーセンタイルに合わせ、深度がほとんど無ければfallbackの範囲を使う。
/// 重いため、compute()で別のisolateから呼ぶ。
DepthPixels? decodeDepthPng((Uint8List, double, double) args) {
  final (png, fallbackNear, fallbackFar) = args;
  final image = img.decodePng(png);
  if (image == null) return null;
  final mm = Uint16List(image.width * image.height);
  var n = 0;
  for (final p in image) {
    mm[n++] = p.r.toInt();
  }
  var (near, far) = (fallbackNear, fallbackFar);
  final samples = [for (var k = 0; k < mm.length; k += 7) if (mm[k] > 0) mm[k]]..sort();
  if (samples.length >= 100) {
    near = samples[samples.length * 2 ~/ 100] / 1000.0;
    far = samples[samples.length * 98 ~/ 100] / 1000.0;
    if (far - near < 0.05) far = near + 0.05;
  }
  final rgba = Uint8List(mm.length * 4);
  var i = 0;
  for (final v in mm) {
    final (r, g, b) = depthColor(v / 1000.0, near, far);
    rgba[i++] = r;
    rgba[i++] = g;
    rgba[i++] = b;
    rgba[i++] = 255;
  }
  return DepthPixels(image.width, image.height, rgba, near, far);
}
