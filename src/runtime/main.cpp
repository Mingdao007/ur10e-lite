#include "simulation.hpp"
#include "log/tlog.hpp"
#include <iostream>
#include <map>
#include <optional>
#include <set>

namespace rb {
J capture(const J& config,const fs::path& dir,const string& mode);

static const char help[]=R"(ur10e-lite
  ur run --scenario FILE --out DIR [--meshes DIR]
  ur goto --scenario FILE [--mark FILE] --out DIR [--meshes DIR]
  ur home --scenario FILE --out DIR [--meshes DIR]
  ur record|teach --io FILE --out DIR
  ur mark NAME --snapshot FILE --out DIR
  ur replay DIR
Motion commands simulate locally. Only record and teach open read-only RTDE sessions.
All output directories must be new.)";

J sample(const Arm& arm,const Observation& s) {
    return fields({{"scope","offline_model"},{"tick",s.tick},{"t",s.t},{"actual_q_rad",array(s.q)},
                   {"actual_qd_rad_s",array(s.qd)},{"tcp_m_rad",array(coordinates(arm.frame(s.q).tcp))}});
}

J simulate(const fs::path& dir,const string& mode,const J& input,const fs::path& meshes) {
    const Scenario plan(input);
    Arm arm;
    std::optional<SelfCheck> collision;
    if(!meshes.empty()) collision.emplace(meshes);
    const auto check=[&](const Q& q) {
        if(collision) {
            auto pair=(*collision)(arm.frame(q));
            require(pair.empty(),"self-intersection at "+pair);
        }
    };
    check(plan.start);
    ServoModel model(plan);
    Controller controller;
    Journal log(dir);
    using namespace tase::log;
    TlogWriter binary(dir.string());
    auto* raw=binary.add_stream<KwrRecord>(std::min(plan.count,8192),R"({"synthetic":true,"source":"zero fixture"})");
    require(raw && binary.start(),"could not initialize TLOG");
    log.append(log.events,fields({{"event","start"},{"command",mode},{"scope","offline_model"},{"scenario",input}}));
    for(int i=0;i<plan.count;++i) {
        const auto& obs=model.observe();
        const Reference ref{plan.reference(arm,i,obs.q),plan.dt};
        check(ref.q);
        const auto request=controller.step(obs,ref);
        const Q setpoint=obs.q+plan.dt*request.qd;
        J row=sample(arm,obs);
        row["reference_q_rad"]=array(ref.q);
        row["request_qd_rad_s"]=array(request.qd);
        row["request_q_rad"]=array(setpoint);
        log.append(log.samples,std::move(row));
        KwrRecord k{};
        k.sequence=i;
        k.parsed_ns=std::llround(obs.t*1e9);
        raw->push(k);
        model.advance(setpoint);
        check(model.observe().q);
    }
    binary.stop();
    require(!raw->drops() && !raw->write_errors() && raw->written()==unsigned(plan.count),"incomplete synthetic TLOG");
    J last=sample(arm,model.observe());
    save(dir/"snapshot.json",last);
    J result=fields({{"scope","offline_model"},{"command",mode},{"ticks",plan.count},
                     {"collision_checked",bool(collision)},{"synthetic_kwr_frames",Json::UInt64(raw->written())}});
    if(mode=="home")
        result["home"]=Home(arm,plan.target,number(input["home_tolerance_rad"])).inspect(arm,model.observe().q);
    last["event"]="end";
    log.append(log.events,last);
    log.finish();
    return result;
}

J replay(const fs::path& dir) {
    J start,end;
    rows(dir/"run.jsonl",[&](const J& event) {
        require(event["scope"]=="offline_model","only offline motion runs are replayable");
        if(start.isNull() && event["event"]=="start") start=event;
        else if(!start.isNull() && end.isNull() && event["event"]=="end") end=event;
        else throw std::runtime_error("unexpected event order");
    });
    require(!start.isNull() && !end.isNull(),"incomplete run");
    const Scenario plan(start["scenario"]);
    require(end["tick"]==plan.count,"missing final tick");
    Controller controller;
    Arm arm;
    int n=0;
    double error=0;
    rows(dir/"samples.jsonl",[&](const J& row) {
        require(row["scope"]==start["scope"] && n<plan.count && row["tick"]==n,"unexpected scope or tick");
        Observation obs{n,number(row["t"]),vec<6>(row["actual_q_rad"]),vec<6>(row["actual_qd_rad_s"])};
        require(obs.t==n*plan.dt,"unexpected sample time");
        const Reference ref{plan.reference(arm,n,obs.q),plan.dt};
        const Q qd=controller.step(obs,ref).qd;
        require(qd.allFinite() && peak(ref.q-vec<6>(row["reference_q_rad"]))<=1e-12,"reference mismatch");
        error=std::max(error,peak(qd-vec<6>(row["request_qd_rad_s"])));
        require(peak(obs.q+plan.dt*qd-vec<6>(row["request_q_rad"]))<=1e-12,"position request mismatch");
        ++n;
    });
    require(n==plan.count,"truncated sample log");
    return fields({{"scope","offline_replay"},{"ticks",n},{"max_request_error_rad_s",error},{"match",error<=1e-12}});
}

int cli(int argc,char** argv) {
    if(argc<2 || string(argv[1])=="--help") {
        std::cout<<help<<'\n';
        return argc<2;
    }
    const string mode=argv[1];
    if(mode=="replay") {
        require(argc==3,"usage: ur replay DIR");
        auto report=replay(argv[2]);
        std::cout<<line(report)<<'\n';
        return !report["match"].asBool();
    }
    const bool passive=mode=="teach" || mode=="record";
    const bool mark=mode=="mark";
    require(passive || mark || mode=="run" || mode=="goto" || mode=="home",help);
    std::set<string> allowed{"--out"};
    if(passive) allowed.insert("--io");
    else if(mark) allowed.insert("--snapshot");
    else {
        allowed.insert("--scenario");
        allowed.insert("--meshes");
        if(mode=="goto") allowed.insert("--mark");
    }
    std::map<string,string> opt;
    for(int i=mark?3:2;i<argc;i+=2) {
        require(allowed.contains(argv[i]) && i+1<argc && *argv[i+1],"bad argument "+string(argv[i]));
        require(opt.emplace(argv[i],argv[i+1]).second,"duplicate option "+string(argv[i]));
    }
    const string key=passive?"--io":mark?"--snapshot":"--scenario";
    require(opt.contains(key) && opt.contains("--out"),help);
    J input=readJson(opt.at(key));
    require(input.isObject(),"expected JSON object");
    if(mode=="goto") {
        input["path"]="joints";
        if(opt.contains("--mark")) input["target_q_rad"]=readJson(opt["--mark"])["actual_q_rad"];
    }
    if(mode=="home") {
        input["path"]="joints";
        input["target_q_rad"]=input["home_q_rad"];
        require(number(input["home_tolerance_rad"])>=0,"invalid Home tolerance");
    }
    const fs::path dir=opt["--out"];
    require(fs::create_directories(dir),"output directory already exists");
    J report;
    if(mark) {
        auto q=vec<6>(input["actual_q_rad"]);
        report=fields({{"name",argv[2]},{"actual_q_rad",array(q)},{"scope",input["scope"]}});
        save(dir/"mark.json",report);
    } else if(passive) report=capture(input,dir,mode);
    else report=simulate(dir,mode,input,opt["--meshes"]);
    save(dir/"summary.json",report);
    std::cout<<line(report)<<'\n';
    return mode=="home" && !report["home"]["inside_joint_tolerance"].asBool();
}
}

int main(int argc,char** argv) try {
    return rb::cli(argc,argv);
} catch(const std::exception& e) {
    std::cerr<<"ur: "<<e.what()<<'\n';
    return 1;
}
