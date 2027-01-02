#pragma once

#include <picojson.h>

#include <cmath>
#include <cstddef>
#include <istream>
#include <new>
#include <stdexcept>
#include <string>

namespace spacecal {

	inline constexpr size_t kMaxJsonBytes = 16 * 1024 * 1024;
	inline constexpr size_t kMaxJsonDepth = 64;

	namespace detail {

		class BoundedParseContext
		{
		public:
			BoundedParseContext(picojson::value* out, size_t depth, size_t maxDepth, bool* depthExceeded, bool* invalidNumber)
			    : out_(out), depth_(depth), maxDepth_(maxDepth), depthExceeded_(depthExceeded), invalidNumber_(invalidNumber)
			{
			}

			bool set_null()
			{
				*out_ = picojson::value();
				return true;
			}

			bool set_bool(bool b)
			{
				*out_ = picojson::value(b);
				return true;
			}

#ifdef PICOJSON_USE_INT64
			bool set_int64(int64_t i)
			{
				*out_ = picojson::value(i);
				return true;
			}
#endif

			bool set_number(double f)
			{
				if (!std::isfinite(f)) {
					if (invalidNumber_) *invalidNumber_ = true;
					return false;
				}
				*out_ = picojson::value(f);
				return true;
			}

			template <typename Iter> bool parse_string(picojson::input<Iter>& in)
			{
				*out_ = picojson::value(picojson::string_type, false);
				return picojson::_parse_string(out_->get<std::string>(), in);
			}

			bool parse_array_start()
			{
				if (depth_ >= maxDepth_) {
					if (depthExceeded_) *depthExceeded_ = true;
					return false;
				}
				*out_ = picojson::value(picojson::array_type, false);
				return true;
			}

			template <typename Iter> bool parse_array_item(picojson::input<Iter>& in, size_t)
			{
				picojson::array& a = out_->get<picojson::array>();
				a.push_back(picojson::value());
				BoundedParseContext ctx(&a.back(), depth_ + 1, maxDepth_, depthExceeded_, invalidNumber_);
				return picojson::_parse(ctx, in);
			}

			bool parse_array_stop(size_t) { return true; }

			bool parse_object_start()
			{
				if (depth_ >= maxDepth_) {
					if (depthExceeded_) *depthExceeded_ = true;
					return false;
				}
				*out_ = picojson::value(picojson::object_type, false);
				return true;
			}

			template <typename Iter> bool parse_object_item(picojson::input<Iter>& in, const std::string& key)
			{
				picojson::object& o = out_->get<picojson::object>();
				BoundedParseContext ctx(&o[key], depth_ + 1, maxDepth_, depthExceeded_, invalidNumber_);
				return picojson::_parse(ctx, in);
			}

		private:
			picojson::value* out_;
			size_t depth_;
			size_t maxDepth_;
			bool* depthExceeded_;
			bool* invalidNumber_;
		};

	}

	inline std::string ParseJson(picojson::value& out, const std::string& json, size_t maxBytes = kMaxJsonBytes,
	                             size_t maxDepth = kMaxJsonDepth)
	{
		out = picojson::value();
		if (json.size() > maxBytes) {
			return "json input exceeds size limit";
		}
		try {
			std::string err;
			bool depthExceeded = false;
			bool invalidNumber = false;
			detail::BoundedParseContext ctx(&out, 0, maxDepth, &depthExceeded, &invalidNumber);
			picojson::_parse(ctx, json.begin(), json.end(), &err);
			if (depthExceeded) {
				out = picojson::value();
				return "json nesting depth exceeded";
			}
			if (invalidNumber) {
				out = picojson::value();
				return "json number overflow";
			}
			return err;
		}
		catch (const std::overflow_error&) {
			out = picojson::value();
			return "json number overflow";
		}
		catch (const std::bad_alloc&) {
			out = picojson::value();
			return "json parser out of memory";
		}
	}

	inline std::string ParseJson(picojson::value& out, std::istream& stream, size_t maxBytes = kMaxJsonBytes,
	                             size_t maxDepth = kMaxJsonDepth)
	{
		std::string buffer;
		char chunk[4096];
		while (stream) {
			stream.read(chunk, sizeof(chunk));
			const std::streamsize got = stream.gcount();
			if (got <= 0) break;
			if (buffer.size() + static_cast<size_t>(got) > maxBytes) {
				out = picojson::value();
				return "json input exceeds size limit";
			}
			buffer.append(chunk, static_cast<size_t>(got));
		}
		return ParseJson(out, buffer, maxBytes, maxDepth);
	}

}
