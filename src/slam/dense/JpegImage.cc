#include "mslam/slam/dense/JpegImage.hh"

#include <csetjmp>
#include <cstdio> // jpeglib.h needs FILE

#include <jpeglib.h>

namespace mslam {

namespace {

static_assert(sizeof(Rgb) == 3, "libjpeg writes rows of packed RGB");

// libjpeg's own handler ends the program; this one jumps back to decodeInto().
struct ErrorHandler {
  jpeg_error_mgr base; // first: libjpeg hands out a pointer to it
  std::jmp_buf back;
};

[[noreturn]] void onError(j_common_ptr decoder) {
  std::longjmp(reinterpret_cast<ErrorHandler *>(decoder->err)->back, 1);
}

void onMessage(j_common_ptr /*decoder*/) {} // not to stderr

// No object with a destructor may live here: the error handler jumps out.
bool decodeInto(std::span<const std::uint8_t> jpeg, RgbImage &image) {
  jpeg_decompress_struct decoder;
  ErrorHandler errors;
  decoder.err = jpeg_std_error(&errors.base);
  errors.base.error_exit = onError;
  errors.base.output_message = onMessage;
  if (setjmp(errors.back) != 0) {
    jpeg_destroy_decompress(&decoder);
    return false;
  }
  jpeg_create_decompress(&decoder);
  jpeg_mem_src(&decoder, jpeg.data(), jpeg.size());
  jpeg_read_header(&decoder, TRUE);
  decoder.out_color_space = JCS_RGB;
  jpeg_start_decompress(&decoder);
  image.width = decoder.output_width;
  image.height = decoder.output_height;
  image.pixels.resize(static_cast<std::size_t>(image.width) * image.height);
  while (decoder.output_scanline < decoder.output_height) {
    JSAMPROW row = reinterpret_cast<JSAMPROW>(
        &image.pixels[static_cast<std::size_t>(decoder.output_scanline) *
                      image.width]);
    jpeg_read_scanlines(&decoder, &row, 1);
  }
  jpeg_finish_decompress(&decoder);
  // A cut or damaged file only warns, and the missing part is grey.
  const bool complete = errors.base.num_warnings == 0;
  jpeg_destroy_decompress(&decoder);
  return complete;
}

} // namespace

std::optional<RgbImage> decodeJpeg(std::span<const std::uint8_t> jpeg) {
  RgbImage image;
  if (jpeg.empty() || !decodeInto(jpeg, image)) {
    return std::nullopt;
  }
  return image;
}

} // namespace mslam
