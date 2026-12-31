#pragma once

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <ranges>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "pugixml.hpp"
#include "zlib.h"

#include "protozero/pbf_builder.hpp"

#include "utl/verify.h"

#include "osm/raw_reader.h"
#include "osm/tags.h"

namespace osr::test {

inline std::string xml_to_pbf(pugi::xml_node const osm) {
  namespace t = osm::tag;

  auto strings = std::vector<std::string_view>{""};
  auto string_idx =
      std::unordered_map<std::string_view, std::uint32_t>{{"", 0U}};
  auto const strings_of = [&](pugi::xml_node const e, char const* child,
                              char const* attr) {
    return e.children(child) |
           std::views::transform([&, attr](pugi::xml_node const c) {
             auto const s = std::string_view{c.attribute(attr).as_string()};
             auto const [it, inserted] = string_idx.emplace(
                 s, static_cast<std::uint32_t>(strings.size()));
             if (inserted) {
               strings.push_back(s);
             }
             return it->second;
           });
  };
  auto const delta_refs = [](pugi::xml_node const e, char const* child) {
    return e.children(child) |
           std::views::transform([child](pugi::xml_node const c) {
             return c.attribute("ref").as_llong() -
                    c.previous_sibling(child).attribute("ref").as_llong();
           });
  };
  auto const add_tags = [&]<typename T>(protozero::pbf_builder<T>& b,
                                        pugi::xml_node const e) {
    auto keys = strings_of(e, "tag", "k");
    auto vals = strings_of(e, "tag", "v");
    b.add_packed_uint32(T::kPackedUint32Keys, keys.begin(), keys.end());
    b.add_packed_uint32(T::kPackedUint32Vals, vals.begin(), vals.end());
  };

  auto data = std::string{};
  auto block = protozero::pbf_builder<t::primitive_block>{data};
  auto const group = [&](char const* type, auto&& add) {
    if (osm.child(type)) {
      auto g = protozero::pbf_builder<t::primitive_group>{
          block, t::primitive_block::kRepeatedPrimitiveGroupPrimitivegroup};
      for (auto const e : osm.children(type)) {
        add(g, e);
      }
    }
  };
  group("node", [&](auto& g, pugi::xml_node const n) {
    auto b = protozero::pbf_builder<t::node>{
        g, t::primitive_group::kRepeatedNodeNodes};
    b.add_sint64(t::node::kRequiredSint64Id, n.attribute("id").as_llong());
    add_tags(b, n);
    b.add_sint64(t::node::kRequiredSint64Lat,
                 std::llround(n.attribute("lat").as_double() * 1e7));
    b.add_sint64(t::node::kRequiredSint64Lon,
                 std::llround(n.attribute("lon").as_double() * 1e7));
  });
  group("way", [&](auto& g, pugi::xml_node const w) {
    auto b =
        protozero::pbf_builder<t::way>{g, t::primitive_group::kRepeatedWayWays};
    b.add_int64(t::way::kRequiredInt64Id, w.attribute("id").as_llong());
    add_tags(b, w);
    auto refs = delta_refs(w, "nd");
    b.add_packed_sint64(t::way::kPackedSint64Refs, refs.begin(), refs.end());
  });
  group("relation", [&](auto& g, pugi::xml_node const r) {
    auto b = protozero::pbf_builder<t::relation>{
        g, t::primitive_group::kRepeatedRelationRelations};
    b.add_int64(t::relation::kRequiredInt64Id, r.attribute("id").as_llong());
    add_tags(b, r);
    auto roles = strings_of(r, "member", "role");
    auto refs = delta_refs(r, "member");
    auto types = r.children("member") |
                 std::views::transform([](pugi::xml_node const m) {
                   auto const type =
                       std::string_view{m.attribute("type").as_string()};
                   return type == "node" ? 0 : type == "way" ? 1 : 2;
                 });
    b.add_packed_int32(t::relation::kPackedInt32RolesSid, roles.begin(),
                       roles.end());
    b.add_packed_sint64(t::relation::kPackedSint64Memids, refs.begin(),
                        refs.end());
    b.add_packed_enum(t::relation::kPackedMemberTypeTypes, types.begin(),
                      types.end());
  });
  {
    auto string_table = protozero::pbf_builder<t::string_table>{
        block, t::primitive_block::kRequiredStringTableStringtable};
    for (auto const s : strings) {
      string_table.add_bytes(t::string_table::kRepeatedBytesS, s.data(),
                             s.size());
    }
  }

  auto header = std::string{};
  protozero::pbf_builder<t::header_block>{header}.add_string(
      t::header_block::kRepeatedStringRequiredFeatures, "OsmSchema-V0.6");

  auto pbf = std::string{};
  auto const write_blob = [&](std::string const& type, std::string const& raw) {
    auto size = compressBound(static_cast<uLong>(raw.size()));
    auto compressed = std::string(size, '\0');
    utl::verify(compress(reinterpret_cast<Bytef*>(compressed.data()), &size,
                         reinterpret_cast<Bytef const*>(raw.data()),
                         static_cast<uLong>(raw.size())) == Z_OK,
                "zlib compress failed");
    compressed.resize(size);

    auto blob = std::string{};
    auto b = protozero::pbf_builder<t::blob>{blob};
    b.add_int32(t::blob::kOptionalInt32RawSize,
                static_cast<std::int32_t>(raw.size()));
    b.add_bytes(t::blob::kOptionalBytesZlibData, compressed);

    auto blob_header = std::string{};
    auto h = protozero::pbf_builder<t::blob_header>{blob_header};
    h.add_string(t::blob_header::kRequiredStringType, type);
    h.add_int32(t::blob_header::kRequiredInt32Datasize,
                static_cast<std::int32_t>(blob.size()));

    auto const n = static_cast<std::uint32_t>(blob_header.size());
    pbf.append({static_cast<char>(n >> 24U), static_cast<char>(n >> 16U),
                static_cast<char>(n >> 8U), static_cast<char>(n)});
    pbf.append(blob_header).append(blob);
  };
  write_blob("OSMHeader", header);
  write_blob("OSMData", data);
  return pbf;
}

inline std::string osm_to_pbf(std::filesystem::path const& osm_xml_path) {
  auto doc = pugi::xml_document{};
  auto const result = doc.load_file(osm_xml_path.c_str());
  utl::verify(result, "{}: {}", osm_xml_path.generic_string(),
              result.description());
  return xml_to_pbf(doc.child("osm"));
}

inline std::string xml_to_pbf(std::string_view const xml) {
  auto doc = pugi::xml_document{};
  auto const result = doc.load_buffer(xml.data(), xml.size());
  utl::verify(result, "{}", result.description());
  return xml_to_pbf(doc.child("osm"));
}

}  // namespace osr::test
