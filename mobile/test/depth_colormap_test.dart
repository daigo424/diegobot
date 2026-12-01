import 'dart:typed_data';

import 'package:diegoctl/services/depth_colormap.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:image/image.dart' as img;

void main() {
  test('depth colors go from red (near) to blue (far), black when missing', () {
    expect(depthColor(0, 0.1, 1.0), (0, 0, 0));
    expect(depthColor(0.1, 0.1, 1.0), (255, 0, 0));
    expect(depthColor(1.0, 0.1, 1.0), (0, 0, 255));
    expect(depthColor(5.0, 0.1, 1.0), (0, 0, 255));
  });

  test('16-bit millimetre PNG is decoded to RGBA', () {
    final depth = img.Image(width: 2, height: 1, format: img.Format.uint16, numChannels: 1);
    depth.setPixelR(0, 0, 100);
    depth.setPixelR(1, 0, 0);
    final pixels = decodeDepthPng((Uint8List.fromList(img.encodePng(depth)), 0.1, 1.0))!;
    expect((pixels.width, pixels.height), (2, 1));
    expect(pixels.rgba, [255, 0, 0, 255, 0, 0, 0, 255]);
  });
}
