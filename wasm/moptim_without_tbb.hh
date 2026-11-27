// Force-included into the moptim library by cmake/wasm.cmake (moptim itself is not edited).
//
// moptim's ExecutionContext.hh only forward-declares detail::HostExecutor, the oneTBB arena, and
// ExecutionContext.cc needs it complete even without oneTBB: the constructor's cleanup destroys a
// std::unique_ptr to it, which GCC 16 and clang reject for an incomplete type. Without oneTBB the
// executor is never created, so an empty definition is enough. Defined only when the TBB path is
// not compiled; delete this file once moptim defines the class in both branches.
#if !defined(MOPTIM_HAS_TBB) || !MOPTIM_HAS_TBB
namespace moptim::detail {
class HostExecutor {};
}  // namespace moptim::detail
#endif
