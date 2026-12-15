#include "journal.hpp"
#include <boost/asio/post.hpp>
#include <fcntl.h>
#include <unistd.h>
#include <cerrno>
#include <sstream>
#include <system_error>

namespace rb {
string contents(const fs::path& path) {
    std::ifstream in(path,std::ios::binary);
    require(bool(in),"cannot read "+path.string());
    std::ostringstream out;
    out<<in.rdbuf();
    require(!in.bad(),"read error "+path.string());
    return out.str();
}
J parse(const string& s) {
    Json::CharReaderBuilder b;
    b["rejectDupKeys"]=true;
    b["failIfExtra"]=true;
    std::unique_ptr<Json::CharReader> reader(b.newCharReader());
    J j;
    string error;
    require(reader->parse(s.data(),s.data()+s.size(),&j,&error),"invalid JSON");
    return j;
}
string line(const J& v) {
    static const auto b=[] {
        Json::StreamWriterBuilder w;
        w["indentation"]="";
        w["emitUTF8"]=true;
        return w;
    }();
    return Json::writeString(b,v);
}
void save(const fs::path& path,const J& v) {
    std::ofstream out(path);
    out<<v<<'\n';
    out.close();
    require(bool(out),"write error "+path.string());
}
File::File(const fs::path& path):fd_(::open(path.c_str(),O_CREAT|O_EXCL|O_WRONLY|O_CLOEXEC,0600)) {
    if(fd_<0) throw std::system_error(errno,std::generic_category(),path.string());
}
File::~File(){::close(fd_);}
int File::append(const string& data) {
    size_t n=0;
    while(n<data.size()) {
        const ssize_t written=::write(fd_,data.data()+n,data.size()-n);
        if(written<0 && errno==EINTR) continue;
        if(written<=0) {
            const int e=written==0?EIO:errno;
            return e;
        }
        n+=size_t(written);
    }
    return 0;
}
J readJson(const fs::path& path) {
    return parse(contents(path));
}

void Journal::append(File& out,J row) {
    boost::asio::post(writer,[this,&out,row=std::move(row)] {
        if(failure) return;
        try {
            if(int e=out.append(line(row)+"\n"))
                throw std::system_error(e,std::generic_category(),"write log");
        } catch(...) {
            failure=std::current_exception();
        }
    });
}

void Journal::finish() {
    writer.join();
    if(failure) std::rethrow_exception(failure);
}
}
