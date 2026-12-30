#pragma once

#include "mslam/slam/dense/JpegImage.hh"

#include <cstdint>
#include <cstdio> // jpeglib.h needs FILE
#include <cstdlib>
#include <vector>

#include <jpeglib.h>

namespace mslam::test {

/// @p image as a JPEG of the best quality, without chroma subsampling.
inline std::vector<std::uint8_t> encodeJpeg(const RgbImage &image) {
  jpeg_compress_struct encoder;
  jpeg_error_mgr errors;
  encoder.err = jpeg_std_error(&errors);
  jpeg_create_compress(&encoder);
  unsigned char *bytes = nullptr;
  unsigned long size = 0;
  jpeg_mem_dest(&encoder, &bytes, &size);
  encoder.image_width = image.width;
  encoder.image_height = image.height;
  encoder.input_components = 3;
  encoder.in_color_space = JCS_RGB;
  jpeg_set_defaults(&encoder);
  jpeg_set_quality(&encoder, 100, TRUE);
  encoder.comp_info[0].h_samp_factor = 1;
  encoder.comp_info[0].v_samp_factor = 1;
  jpeg_start_compress(&encoder, TRUE);
  while (encoder.next_scanline < encoder.image_height) {
    std::vector<Rgb> pixels(image.width);
    for (unsigned int column = 0; column < image.width; ++column) {
      pixels[column] = image.at(column, encoder.next_scanline);
    }
    JSAMPROW row = reinterpret_cast<JSAMPROW>(pixels.data());
    jpeg_write_scanlines(&encoder, &row, 1);
  }
  jpeg_finish_compress(&encoder);
  jpeg_destroy_compress(&encoder);
  std::vector<std::uint8_t> jpeg(bytes, bytes + size);
  std::free(bytes);
  return jpeg;
}

} // namespace mslam::test
