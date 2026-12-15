#pragma once
#include "motion.hpp"
#include <boost/asio/thread_pool.hpp>
#include <exception>
#include <fstream>

namespace rb {
using std::string;
class File {
    int fd_;
    string pending_;
public:
    explicit File(const fs::path& path);
    ~File();
    File(const File&)=delete;
    File& operator=(const File&)=delete;
    int append(const string& data);
};

struct Journal {
    File events, samples;
    std::exception_ptr failure;
    boost::asio::thread_pool writer{1};

    explicit Journal(const fs::path& dir):events(dir/"run.jsonl"),samples(dir/"samples.jsonl") {}
    ~Journal() { writer.join(); }
    void append(File& out,J row);
    void finish();
};

J parse(const string& text);
J readJson(const fs::path& path);
string line(const J& value);
void save(const fs::path& path,const J& value);

template<class Read>
void rows(const fs::path& path,Read read) {
    require(fs::is_regular_file(path),"missing "+path.string());
    std::ifstream in(path);
    string s;
    size_t n=0;
    try {
        while(std::getline(in,s)) {
            ++n;
            J row=parse(s);
            require(row.isObject(),"expected JSON object");
            read(std::move(row));
        }
        require(in.eof()&&!in.bad(),"read failed");
    } catch(const std::exception& e) {
        throw std::runtime_error(path.string()+":"+std::to_string(n)+": "+e.what());
    }
}
}
