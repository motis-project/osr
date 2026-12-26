#include <filesystem>

namespace osm {
struct raw_reader;
}  // namespace osm

namespace osr {

void extract(bool with_platforms,
             std::filesystem::path const& in,
             std::filesystem::path const& out,
             std::filesystem::path const& elevation_dir);

void extract(bool with_platforms,
             osm::raw_reader pbf,
             std::filesystem::path const& out,
             std::filesystem::path const& elevation_dir);

}  // namespace osr