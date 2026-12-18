// Copyright (c) 2018, Benjamin Shropshire,
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its contributors
//    may be used to endorse or promote products derived from this software
//    without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#ifndef STL_TO_PS_PARSER_SUPPORT_H_
#define STL_TO_PS_PARSER_SUPPORT_H_

#include <cstdint>
#include <functional>
#include <iostream>
#include <string>

namespace stl2ps_parser {

struct location_type {
  struct position {
    const std::string* filename = nullptr;
    std::uint32_t line;
    std::uint32_t column;
  };
  position begin;
  position end;
};

inline std::ostream& operator<< (std::ostream& o, const location_type::position& p) {
    if (p.filename) o << *p.filename << ':';
    return o << p.line << ':' << p.column;
}

inline std::ostream& operator<< (std::ostream& o, const location_type& s) {
  auto last = s.end;
  if (last.column) last.column--;

  o << s.begin;
  if (last.filename && (!s.begin.filename || *s.begin.filename != *last.filename))
    o << '-' << last;
  else if (s.begin.line != last.line)
    o << '-' << last.line  << ':' << last.column;
  else if (s.begin.column != last.column)
    o << '-' << last.column;
  return o;
}

// A state object passed to the lexer and parser.
// For the lexer, use ${yy}set_extra/${yy}get_extra
// For the paser use %parse-param
struct ScannerExtra {
  // The file name being handled.
  std::string* filename;
  // The sink for output from the generated code.
  std::function<void(const std::string&)> outp;
};

// Print an error message to STDERR
// Args:
//  filename:
//  bl: begin line number
//  bc: begin column number
//  el: end line number
//  ec: end column number
//  msg: an arbitrary message.
void Error(const std::string* filename, std::uint32_t bl, std::uint32_t bc,
           std::uint32_t el, std::uint32_t ec, const std::string& msg,
           const ScannerExtra* e);

void Error(location_type const& loc, std::string const& msg, const ScannerExtra* e);

}  // namespace stl2ps_parser

#endif  // STL_TO_PS_PARSER_SUPPORT_H_
