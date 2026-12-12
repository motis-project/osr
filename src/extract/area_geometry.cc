#include "osr/extract/area_geometry.h"

#include "rtree.h"

#include "utl/verify.h"

namespace osr {

namespace {

std::array<double, 2> to_array(point const p) {
  return {static_cast<double>(p.lat_), static_cast<double>(p.lng_)};
}

}  // namespace

box_index::box_index() : rtree_{rtree_new()} {
  utl::verify(rtree_ != nullptr, "rtree creation failed");
}

box_index::~box_index() { rtree_free(rtree_); }

void box_index::insert(point_box const& b, std::size_t const item) {
  rtree_insert(rtree_, to_array(b.min_).data(), to_array(b.max_).data(),
               reinterpret_cast<void*>(item));
}

void box_index::find(point_box const& b, std::vector<std::size_t>& out) const {
  out.clear();
  rtree_search(
      rtree_, to_array(b.min_).data(), to_array(b.max_).data(),
      [](double const*, double const*, void const* item, void* udata) {
        static_cast<std::vector<std::size_t>*>(udata)->push_back(
            reinterpret_cast<std::size_t>(item));
        return true;
      },
      &out);
}

bool box_index::intersects(point_box const& b) const {
  auto found = false;
  rtree_search(
      rtree_, to_array(b.min_).data(), to_array(b.max_).data(),
      [](double const*, double const*, void const*, void* udata) {
        *static_cast<bool*>(udata) = true;
        return false;
      },
      &found);
  return found;
}

}  // namespace osr
