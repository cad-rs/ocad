//! Surface-surface intersection truth probe (the DRAWEXE oracle, the
//! same capture machinery the audit-step driver encodes): for each
//! specimen pair the corpus's failing intersection cases restore, the
//! reference `intersect` runs in DRAWEXE and the truth — the result
//! curve count, per-curve type, and per-curve bounds — is extracted
//! through `puts` markers and dumped as JSON under
//! `temp/intss-truth/`. The pinned engine tests read the same JSON and
//! compare our counts, types, and bounds against the reference's.
//!
//! Invocation: `cargo xtask probe-intss [--occt-root <path>]`
//! (the default root is `$OCCT_SRC_ROOT`). Requires the local dataset
//! checkout at `/Users/alex/works/opencascade-dataset-7.9.0` for the
//! specimen carriers.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

/// One specimen: a name, the two carrier files (or an inline draw
/// script prefix), and the optional tolerance argument.
struct Specimen {
    name: &'static str,
    a: &'static str,
    b: &'static str,
    tol: Option<&'static str>,
    /// Inline DRAW commands prepended (the constructed surfaces).
    prefix: &'static str,
    /// The surface variable names the `intersect` line references.
    surfaces: (&'static str, &'static str),
    /// A full replacement body (construction chains): the restore +
    /// intersect + curve-marker scaffolding is skipped and the script's
    /// own `TRUTH:<key>:<text>` markers are captured verbatim as facts.
    chain: Option<&'static str>,
}

macro_rules! specimen {
    ($($field:ident : $value:expr),* $(,)?) => {
        Specimen { $($field: $value,)* chain: None }
    };
}

const SPECIMENS: [Specimen; 47] = [
    specimen! {
        name: "bug139",
        a: "OCC139-1.draw",
        b: "OCC139-2.draw",
        tol: None,
        prefix: "",
        surfaces: ("s1", "s2"),
    },
    specimen! {
        name: "bug236",
        a: "OCC236a.rle",
        b: "OCC236b.rle",
        tol: None,
        prefix: "",
        surfaces: ("s1", "s2"),
    },
    specimen! {
        name: "bug237",
        a: "OCC236b.rle",
        b: "OCC237b.rle",
        tol: None,
        prefix: "",
        surfaces: ("s1", "s2"),
    },
    specimen! {
        name: "bug324",
        a: "OCC324a.draw",
        b: "OCC324b.draw",
        tol: None,
        prefix: "",
        surfaces: ("s1", "s2"),
    },
    specimen! {
        name: "bug504",
        a: "OCC504a.draw",
        b: "OCC504b.draw",
        tol: None,
        prefix: "",
        surfaces: ("s1", "s2"),
    },
    specimen! {
        name: "bug513",
        a: "OCC513a.draw",
        b: "OCC513b.draw",
        tol: None,
        prefix: "",
        surfaces: ("s1", "s2"),
    },
    specimen! {
        name: "bug567",
        a: "OCC567a.draw",
        b: "OCC567b.draw",
        tol: None,
        prefix: "",
        surfaces: ("s1", "s2"),
    },
    specimen! {
        name: "bug6474",
        a: "OCC6474-s1.draw",
        b: "OCC6474-s2.draw",
        tol: None,
        prefix: "",
        surfaces: ("s1", "s2"),
    },
    specimen! {
        name: "bug21750",
        a: "",
        b: "",
        tol: Some("1e-7"),
        prefix: "cylinder c1 1031.3339148728076 -113.25868616662650 56.152387686082520 -0.86602540378443815 0.50000000000000089 0.0 -0.50000000000000089 -0.86602540378443815 0.0 76.499999999999986\ncylinder c2 1017.0706583606553 -103.24955863669388 56.152387686082548 0.86602540378443915 -0.49999999999999933 0.0 0.49999999999999933 0.86602540378443915 0.0 76.499999999999986\n",
        surfaces: ("c1", "c2"),
    },
    specimen! {
        name: "bug20524",
        a: "OCC20524-surf1.draw",
        b: "OCC20524-surf2.draw",
        tol: None,
        prefix: "",
        surfaces: ("s1", "s2"),
    },
    specimen! {
        name: "bug27079",
        a: "bug27079_s1.draw",
        b: "bug27079_s2.draw",
        tol: None,
        prefix: "",
        surfaces: ("s1", "s2"),
    },
    specimen! {
        name: "bug23178",
        a: "",
        b: "",
        tol: None,
        prefix: "cylinder s1 4.999999999813 1.35836143386791 0.20975890778078 -1 0 0 0 0 1 10\ncylinder s2 9.999999999813 9.1401960568287 0.11837300583107 0 -0.75870713028692 0.651431877061437 0 -0.651431877061437 -0.75870713028692 5\n",
        surfaces: ("s1", "s2"),
    },
    specimen! {
        name: "bug28222_2",
        a: "",
        b: "",
        tol: None,
        prefix: "cylinder s1 -35 13.3706576198285 30.5814570420266 0 -0.258819045102521 -0.965925826289068 0 0.965925826289068 -0.258819045102521 11\ncylinder s2 0 0 0 1 0 0 0 0 -1 16.5\n",
        surfaces: ("s1", "s2"),
    },
    specimen! {
        name: "bug28222_3",
        a: "",
        b: "",
        tol: None,
        prefix: "cylinder s1 -9 -5 -2.2058 0 -1 0 0.001\ncylinder s2 0 0 -2.2058 0 0 -1 9\n",
        surfaces: ("s1", "s2"),
    },
    Specimen {
        name: "bug32850",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
cylinder s1 25.8071575178163 0 -373.974517822281 0 1 0 -1.73024882663956e-06 0 0.999999999998503 408.974517822893
trim s1 s1 0 0.0225015452057227 -146.010003766057 2146.01000376606
cylinder s2 0 1974.19284248218 -373.974517822281 1 0 0 -0 1.73024882663956e-06 0.999999999998503 408.974517822893
trim s2 s2 0 0.0225015452057227 -146.010003766057 946.010003766057
mkface f1 s1
mkface f2 s2
set log [bopcurves f1 f2]
puts "TRUTH:log:[join [split $log "\n"] " | "]"
foreach c [lsort [directory c_*]] {
  if {[catch {
    bounds $c u1 u2
    set a [dval u1]; set b [dval u2]
    cvalue $c $a ax ay az
    cvalue $c $b bx by bz
    set w [string map {"\n" " "} [whatis $c]]
    set lm [string map {"\n" " "} [length $c 1e-4]]
    cvalue $c [expr {0.5*($a+$b)}] mx my mz
    puts "TRUTH:$c:${w}|bounds=$a $b|start=[dval ax] [dval ay] [dval az]|end=[dval bx] [dval by] [dval bz]|mid=[dval mx] [dval my] [dval mz]|len=$lm"
  } emsg]} { puts "TRUTH:$c:err $emsg" }
}
"#,
        ),
    },
    Specimen {
        name: "bug31552",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
cylinder s1 0 557.800010681152 0 0 0 1 0 1 0  347.850006103516
trim s1 s1 3.2385 6.28319 -39.957 39.957
cylinder s2 5.45639675193397 189.209310035068 0 -0.254420004160252 0.96709382248213 0 0.96709382248213 0.254420004160252 0 88.5
trim s2 s2 6.19592 6.37045 0 10.0002
if {[catch {intersect res s1 s2} msg]} {
  puts "TRUTH:log:ERR $msg"
} else {
  puts "TRUTH:log:[join [split $msg " "] " | "]"
}
foreach c [lsort [directory res*]] {
  if {[catch {
    bounds $c u1 u2
    set a [dval u1]; set b [dval u2]
    cvalue $c $a ax ay az
    cvalue $c $b bx by bz
    set w [string map {"\n" " "} [whatis $c]]
    set lm [string map {"\n" " "} [length $c 1e-4]]
    cvalue $c [expr {0.5*($a+$b)}] mx my mz
    puts "TRUTH:$c:${w}|bounds=$a $b|start=[dval ax] [dval ay] [dval az]|end=[dval bx] [dval by] [dval bz]|mid=[dval mx] [dval my] [dval mz]|len=$lm"
  } emsg]} { puts "TRUTH:$c:err $emsg" }
}
puts "TRUTH:whatis_s1:[string map {"\n" " "} [whatis s1]]"
puts "TRUTH:whatis_s2:[string map {"\n" " "} [whatis s2]]"
"#,
        ),
    },
    specimen! {
        name: "bug24648",
        a: "",
        b: "",
        tol: None,
        prefix: "cone s1 60 0\ntorus s2 30 20\n",
        surfaces: ("s1", "s2"),
    },
    Specimen {
        name: "bug30202_2",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
set dir /Users/alex/works/opencascade-dataset-7.9.0/brep
restore [file join $dir bug30202_src.brep] b1
restore [file join $dir bug30202_tool.brep] b2
explode b1 f
explode b2 f
puts "TRUTH:dump15:[string range [string map {"\n" " | "} [dump b1_5]] 0 500]"
puts "TRUTH:dump27:[string range [string map {"\n" " | "} [dump b2_7]] 0 500]"
if {[catch {bopcurves b1_5 b2_7 -2d} msg]} { puts "TRUTH:bop:err $msg" } else { puts "TRUTH:bop:[join [split $msg "\n"] " | "]" }
"#,
        ),
    },
    specimen! {
        name: "bug28222_1",
        a: "bug28222_s1_cyl_read_d2.draw",
        b: "bug28222_s2_cyl_read_d2.draw",
        tol: None,
        prefix: "",
        surfaces: ("s1", "s2"),
    },
    Specimen {
        name: "bug24772",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
set dir /Users/alex/works/opencascade-dataset-7.9.0
restore [file join $dir brep bug24772_s1.draw] s1
restore [file join $dir brep bug24772_s2.draw] s2
restore [file join $dir others bug24772_s3.draw] s3
foreach {tag a b} {r1 s1 s2 r2 s2 s3} {
  puts "TRUTH:${tag}.log:[join [split [intersect $tag $a $b] " "] " | "]"
  foreach c [lsort [directory ${tag}*]] {
    if {[catch {
      bounds $c u1 u2
      set lo [dval u1]; set hi [dval u2]
      cvalue $c $lo ax ay az
      cvalue $c $hi bx by bz
      set w [string map {"\n" " "} [whatis $c]]
      set lm [string map {"\n" " "} [length $c 1e-4]]
      puts "TRUTH:$c:${w}|bounds=$lo $hi|start=[dval ax] [dval ay] [dval az]|end=[dval bx] [dval by] [dval bz]|len=$lm"
    } emsg]} { puts "TRUTH:$c:err $emsg" }
  }
}
"#,
        ),
    },
    specimen! {
        name: "bug25898",
        a: "bug25898_x001_1.draw",
        b: "bug25898_x001_2.draw",
        tol: None,
        prefix: "",
        surfaces: ("s1", "s2"),
    },
    specimen! {
        name: "bug27079_2",
        a: "bug27079_s3.draw",
        b: "bug27079_s4.draw",
        tol: None,
        prefix: "",
        surfaces: ("s1", "s2"),
    },
    specimen! {
        name: "bug429",
        a: "OCC429a.draw",
        b: "OCC429b.draw",
        tol: None,
        prefix: "",
        surfaces: ("s1", "s2"),
    },
    Specimen {
        name: "bug26509",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            // The 26509 corpus chain (built exactly as the case writes it;
            // each case re-runs the construction so session state cannot
            // leak across cases). Facts: the prism face order (the Mass
            // lines lprops prints right after each TRUTHNEXT:area marker),
            // then per case the bopcurves count/tolerance and the section
            // result's counts/mass/tolerances.
            r#"
proc build {} {
  foreach v {c1 c2 c3 f1 f2 p1 p2 p1_1 p1_2 p1_3 p1_4 p2_1 p2_2} { global $v }
  circle c1 0 0 0 0 -1 0 75
  circle c2 0 0 0 0 -1 0 65
  mkedge c1 c1
  mkedge c2 c2
  wire c1 c1
  wire c2 c2
  orientation c2 R
  mkplane f1 c1 1
  add c2 f1
  prism p1 f1 0 1000 0
  trotate p1 0 0 0 0 0 1 180
  circle c3 50 500 -2000 0 0 1 50
  mkedge c3 c3
  wire c3 c3
  mkplane f2 c3 1
  prism p2 f2 0 0 4000
  explode p1 f
  explode p2 f
  trotate p2_1 0 500 0 1 0 0 -77
  trotate p2_1 0 0 0 0 0 1 180
}
proc line1 {cmd} {
  set m [string map {\n "; "} [uplevel 1 $cmd]]
  return $m
}
build
puts "TRUTH:nbshapes_p1:[line1 {nbshapes p1}]"
foreach n {p1_1 p1_2 p1_3 p2_1 p2_2} {
  set m [lprops $n 1e-4]
  puts "TRUTH:area_$n:[string map {\n "; " } $m]"
  set w [whatis $n]
  puts "TRUTH:whatis_$n:$w"
}
build
foreach k {1 2 3 4 5 6} {
  build
  set tag "case$k"
  if {$k == 2 || $k == 6} {
    trotate p1_2 0 0 0 1.22464679914735e-16 1 0 "-1.57079632679489655800*180/pi"
  }
  if {$k == 3 || $k == 4} {
    trotate p1_2 0 0 0 1.22464679914735e-16 1 0 "1.57079632679489655800*180/pi"
  }
  if {$k == 4} { tmirror p2_1 0 -500 0 0 1 0 }
  if {$k == 5 || $k == 6} {
    trotate p2_1 -49.9999999999998, 1448.74012957047, -449.90210868773 1.19325918102424e-16, 0.974370064785235, -0.224951054343865 "-1.26610367277949897868*180/pi"
  }
  if {[catch {regexp {Tolerance Reached=+([-0-9.+eE]+)\n+([-0-9.+eE]+)} [bopcurves p1_2 p2_1 -2d] full toler nbcurv} msg]} {
    puts "TRUTH:$tag.bopcurves:failed: $msg"
    continue
  }
  puts "TRUTH:$tag.nb:$nbcurv"
  puts "TRUTH:$tag.toler:$toler"
  for {set i 1} {$i <= $nbcurv} {incr i} {
    if {[catch {
      bounds c_$i u1 u2
      set a [dval u1]; set b [dval u2]
      cvalue c_$i $a ax ay az
      cvalue c_$i $b bx by bz
      set rr [bounds c_$i uu1 uu2]
      set w [string map {\n " "} [whatis c_$i]]
      set lm [string map {\n " "} [length c_$i 1e-4]]
      cvalue c_$i [expr {0.5*($a+$b)}] mx my mz
      puts "TRUTH:$tag.c$i:$w|bounds=[dval uu1] [dval uu2]|start=[dval ax] [dval ay] [dval az]|end=[dval bx] [dval by] [dval bz]|mid=[dval mx] [dval my] [dval mz]|len=$lm"
    } msg]} {
      puts "TRUTH:$tag.c$i:err $msg"
    }
  }
  if {[catch {bsection result p1_2 p2_1} msg]} {
    puts "TRUTH:$tag.bsection:failed: $msg"
    continue
  }
  puts "TRUTH:$tag.nbshapes_result:[line1 {nbshapes result}]"
  set m [lprops result 1e-4]
  puts "TRUTH:$tag.mass_result:[string map {\n "; " } $m]"
  puts "TRUTH:$tag.tolerance_result:[line1 {tolerance result}]"
}
"#,
        ),
    },
    Specimen {
        name: "bug24676",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
set dir /Users/alex/works/opencascade-dataset-7.9.0/brep
restore [file join $dir bug24676_b2.brep] b2
for {set i 1} {$i <= 6} {incr i} {
  foreach v [directory c_*] { unset $v }
  restore [file join $dir bug24676_b1_${i}.brep] b1_$i
  set log [bopcurves b1_$i b2]
  puts "TRUTH:i${i}.log:[join [split $log "\n"] " | "]"
  if {[regexp {Tolerance Reached=+([-0-9.+eE]+)\n+([-0-9.+eE]+)} $log full Toler NbCurv]} {
    puts "TRUTH:i${i}.toler:$Toler"
    puts "TRUTH:i${i}.nb:$NbCurv"
    for {set k 1} {$k <= $NbCurv} {incr k} {
      if {[catch {
        bounds c_$k u1 u2
        set a [dval u1]; set b [dval u2]
        cvalue c_$k $a ax ay az
        cvalue c_$k $b bx by bz
        set w [string map {"\n" " "} [whatis c_$k]]
        set lm [string map {"\n" " "} [length c_$k 1e-4]]
        cvalue c_$k [expr {0.5*($a+$b)}] mx my mz
        puts "TRUTH:i${i}.c$k:${w}|bounds=$a $b|start=[dval ax] [dval ay] [dval az]|end=[dval bx] [dval by] [dval bz]|mid=[dval mx] [dval my] [dval mz]|len=$lm"
      } emsg]} { puts "TRUTH:i${i}.c$k:err $emsg" }
    }
  } else { puts "TRUTH:i${i}.regexp:failed" }
}
"#,
        ),
    },
    Specimen {
        name: "bug25820",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
set dir /Users/alex/works/opencascade-dataset-7.9.0/brep
foreach {tag tf of} {
  c1 OCC25820-Translation_1.brep b2_2
  c2 OCC25820-Translation_2.brep b2_4
  c3 OCC25820-Translation_3.brep b2_3
} {
  foreach v [directory c_*] { unset $v }
  restore [file join $dir OCC25820-Revolution_5.brep] b1
  explode b1 f
  copy b1_4 b1
  restore [file join $dir $tf] b2
  explode b2 f
  copy $of b2
  set log [bopcurves b1 b2]
  puts "TRUTH:${tag}.log:[join [split $log "\n"] " | "]"
  if {[regexp {Tolerance Reached=+([-0-9.+eE]+)\n+([-0-9.+eE]+)} $log full Toler NbCurv]} {
    puts "TRUTH:${tag}.toler:$Toler"
    puts "TRUTH:${tag}.nb:$NbCurv"
    for {set k 1} {$k <= $NbCurv} {incr k} {
      if {[catch {
        bounds c_$k u1 u2
        set a [dval u1]; set b [dval u2]
        cvalue c_$k $a ax ay az
        cvalue c_$k $b bx by bz
        set w [string map {"\n" " "} [whatis c_$k]]
        set lm [string map {"\n" " "} [length c_$k 1e-4]]
        cvalue c_$k [expr {0.5*($a+$b)}] mx my mz
        puts "TRUTH:${tag}.c$k:${w}|bounds=$a $b|start=[dval ax] [dval ay] [dval az]|end=[dval bx] [dval by] [dval bz]|mid=[dval mx] [dval my] [dval mz]|len=$lm"
      } emsg]} { puts "TRUTH:${tag}.c$k:err $emsg" }
    }
  } else { puts "TRUTH:${tag}.regexp:failed" }
}
"#,
        ),
    },
    Specimen {
        name: "bug32701",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
set dir /Users/alex/works/opencascade-dataset-7.9.0/brep
restore [file join $dir bug32701s.brep] s
restore [file join $dir bug32701t.brep] t
explode t f
foreach fn {t_3 t_4} {
  foreach v [directory c_*] { unset $v }
  set log [bopcurves s $fn -2d]
  puts "TRUTH:${fn}.log:[join [split $log "\n"] " | "]"
  if {[regexp {Tolerance Reached=+([-0-9.+eE]+)\n+([-0-9.+eE]+)} $log full Toler NbCurv]} {
    puts "TRUTH:${fn}.toler:$Toler"
    puts "TRUTH:${fn}.nb:$NbCurv"
    for {set k 1} {$k <= $NbCurv} {incr k} {
      if {[catch {
        bounds c_$k u1 u2
        set a [dval u1]; set b [dval u2]
        cvalue c_$k $a ax ay az
        cvalue c_$k $b bx by bz
        set w [string map {"\n" " "} [whatis c_$k]]
        set lm [string map {"\n" " "} [length c_$k 1e-4]]
        cvalue c_$k [expr {0.5*($a+$b)}] mx my mz
        puts "TRUTH:${fn}.c$k:${w}|bounds=$a $b|start=[dval ax] [dval ay] [dval az]|end=[dval bx] [dval by] [dval bz]|mid=[dval mx] [dval my] [dval mz]|len=$lm"
      } emsg]} { puts "TRUTH:${fn}.c$k:err $emsg" }
    }
  } else { puts "TRUTH:${fn}.regexp:failed" }
}
"#,
        ),
    },
    Specimen {
        name: "bug32849",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
set dir /Users/alex/works/opencascade-dataset-7.9.0/brep
restore [file join $dir bug32849_s1] s1
restore [file join $dir bug32849_s2] s2
mkface f1 s1
mkface f2 s2
foreach v [directory c_*] { unset $v }
set log [bopcurves f1 f2 -2d]
puts "TRUTH:log:[join [split $log "\n"] " | "]"
if {[regexp {Tolerance Reached=+([-0-9.+eE]+)\n+([-0-9.+eE]+)} $log full Toler NbCurv]} {
  puts "TRUTH:toler:$Toler"
  puts "TRUTH:nb:$NbCurv"
  for {set k 1} {$k <= $NbCurv} {incr k} {
    if {[catch {
      bounds c_$k u1 u2
      set a [dval u1]; set b [dval u2]
      cvalue c_$k $a ax ay az
      cvalue c_$k $b bx by bz
      set w [string map {"\n" " "} [whatis c_$k]]
      set lm [string map {"\n" " "} [length c_$k 1e-4]]
      cvalue c_$k [expr {0.5*($a+$b)}] mx my mz
      puts "TRUTH:c$k:${w}|bounds=$a $b|start=[dval ax] [dval ay] [dval az]|end=[dval bx] [dval by] [dval bz]|mid=[dval mx] [dval my] [dval mz]|len=$lm"
    } emsg]} { puts "TRUTH:c$k:err $emsg" }
  }
} else { puts "TRUTH:regexp:failed" }
"#,
        ),
    },
    Specimen {
        name: "bug565",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
set dir /Users/alex/works/opencascade-dataset-7.9.0/geom
restore [file join $dir OCC565a.draw] s1
restore [file join $dir OCC565b.draw] s2
trim s1x s1 0 2*pi 0 2.8
trim s2x s2 0 2*pi 0 2.8
if {[catch {intersect result s1x s2x} msg2]} {
  puts "TRUTH:res.failed:$msg2"
} else {
  puts "TRUTH:res.log:[join [split $msg2 "\n"] " | "]"
  foreach c [lsort [directory result*]] {
    if {[catch {
      bounds $c u1 u2
      set a [dval u1]; set b [dval u2]
      cvalue $c $a ax ay az
      cvalue $c $b bx by bz
      set w [string map {"\n" " "} [whatis $c]]
      set lm [string map {"\n" " "} [length $c 1e-4]]
      cvalue $c [expr {0.5*($a+$b)}] mx my mz
      puts "TRUTH:res.$c:${w}|bounds=$a $b|start=[dval ax] [dval ay] [dval az]|end=[dval bx] [dval by] [dval bz]|mid=[dval mx] [dval my] [dval mz]|len=$lm"
      catch { puts "TRUTH:dump.$c:[string range [string map {"\n" "; "} [dump $c]] 0 400]" }
    } emsg]} { puts "TRUTH:res.$c:err $emsg" }
  }
}
"#,
        ),
    },
    Specimen {
        name: "bug431",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
set dir /Users/alex/works/opencascade-dataset-7.9.0/geom
restore [file join $dir OCC431a.draw] su1
restore [file join $dir OCC431b.draw] su2
if {[catch {intersect result su1 su2} msg]} {
  puts "TRUTH:failed:$msg"
} else {
  puts "TRUTH:log:[join [split $msg "\n"] " | "]"
  foreach c [lsort [directory result*]] {
    if {[catch {
      bounds $c u1 u2
      set a [dval u1]; set b [dval u2]
      cvalue $c $a ax ay az
      cvalue $c $b bx by bz
      set w [string map {"\n" " "} [whatis $c]]
      set lm [string map {"\n" " "} [length $c 1e-4]]
      cvalue $c [expr {0.5*($a+$b)}] mx my mz
      puts "TRUTH:$c:${w}|bounds=$a $b|start=[dval ax] [dval ay] [dval az]|end=[dval bx] [dval by] [dval bz]|mid=[dval mx] [dval my] [dval mz]|len=$lm"
    } emsg]} { puts "TRUTH:$c:err $emsg" }
  }
}
"#,
        ),
    },
    Specimen {
        name: "bug271",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
set dir /Users/alex/works/opencascade-dataset-7.9.0/brep
restore [file join $dir OCC271a.rle] su1
restore [file join $dir OCC271b.rle] su2
set U1 2.315721254379057e-16
set U2 0.01131870392278708
set V1 226.9760100729095
set V2 203.7283534809051
if {[catch {intersect result su1 su2 $U1 $V1 $U2 $V2} msg]} {
  puts "TRUTH:failed:$msg"
} else {
  puts "TRUTH:log:[join [split $msg "\n"] " | "]"
  foreach c [lsort [directory result*]] {
    if {[catch {
      bounds $c u1 u2
      set a [dval u1]; set b [dval u2]
      cvalue $c $a ax ay az
      cvalue $c $b bx by bz
      set w [string map {"\n" " "} [whatis $c]]
      set lm [string map {"\n" " "} [length $c 1e-4]]
      cvalue $c [expr {0.5*($a+$b)}] mx my mz
      puts "TRUTH:$c:${w}|bounds=$a $b|start=[dval ax] [dval ay] [dval az]|end=[dval bx] [dval by] [dval bz]|mid=[dval mx] [dval my] [dval mz]|len=$lm"
    } emsg]} { puts "TRUTH:$c:err $emsg" }
  }
}
"#,
        ),
    },
    Specimen {
        name: "bug29807",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
set dir /Users/alex/works/opencascade-dataset-7.9.0/brep
restore [file join $dir bug29807-obj.brep] b1
restore [file join $dir bug29807-tool.brep] b2
explode b1 f
explode b2 f
foreach v [directory c_*] { unset $v }
set log [bopcurves b1_5 b2_2 -2d]
puts "TRUTH:i1001.log:[join [split $log "\n"] " | "]"
regexp {Tolerance Reached=+([-0-9.+eE]+)\n+([-0-9.+eE]+)} $log full Toler NbCurv
puts "TRUTH:i1001.toler:$Toler"
puts "TRUTH:i1001.nb:$NbCurv"
nurbsconvert f1 b1_5
foreach v [directory c_*] { unset $v }
set log [bopcurves f1 b2_2 -2d]
puts "TRUTH:i2001.log:[join [split $log "\n"] " | "]"
regexp {Tolerance Reached=+([-0-9.+eE]+)\n+([-0-9.+eE]+)} $log full Toler NbCurv
puts "TRUTH:i2001.toler:$Toler"
puts "TRUTH:i2001.nb:$NbCurv"
"#,
        ),
    },
    Specimen {
        name: "bug27937_2",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
ellipse c1 0 0 0 0 0 1 6.03031367203927 3.11993062568844
extsurf s1 c1 0 0 1
cylinder s2 0 0 0 1 0 0 0.249128788767645
set n [intersect result s1 s2]
puts "TRUTH:names:[join $n " | "]"
foreach c [lsort $n] {
  bounds $c u1 u2
  set a [dval u1]; set b [dval u2]
  puts "TRUTH:$c.len:[string map {"\n" " "} [length $c 1e-4]]"
  puts "TRUTH:$c.bounds:$a $b"
}
"#,
        ),
    },
    Specimen {
        name: "bug24418_2",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
ptorus b1 25 24 90
plane p 20 20 10 0 0 1
pcone b2 p 10 8 40
explode b1 f; copy b1_1 b1
explode b2 f; copy b2_1 b2
mksurface s1 b1
mksurface s2 b2
trimu s1t s1 0 1.5707963267948966
trimv s2t s2 0 40.049968789001575
set n [intersect ii s1t s2t]
puts "TRUTH:names:[join $n " | "]"
foreach c [lsort $n] {
  bounds $c u1 u2
  set a [dval u1]; set b [dval u2]
  puts "TRUTH:$c.len:[string map {"\n" " "} [length $c 1e-4]]"
  puts "TRUTH:$c.bounds:$a $b"
}
"#,
        ),
    },
    Specimen {
        name: "bug20766",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
OCC20766 plane 1 0 0 3522.4299999999998
set x -3522.4299999999998
set y 2540
set z -1461.4300000000001
set dx 5449.7857099692965
set dy 0
set dz 5537.6938973109054
set PI180 0.017453292519943295
set semi-angle [expr {0.46689346637921703 / ${PI180}}]
cone c ${x} ${y} ${z} ${dx} ${dy} ${dz} ${semi-angle} 0.
if {[catch {set n [intersect result plane c]} msg]} {
  puts "TRUTH:status:ERR $msg"
} else {
  puts "TRUTH:status:OK [join $n " | "]"
}
"#,
        ),
    },
    Specimen {
        name: "bug333",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
restore /Users/alex/works/opencascade-dataset-7.9.0/geom/OCC333a.draw s1
restore /Users/alex/works/opencascade-dataset-7.9.0/geom/OCC333b.draw s2
set n [intersect result s1 s2]
puts "TRUTH:names:[join $n " | "]"
foreach c [lsort $n] {
  puts "TRUTH:$c.len:[string map {"\n" " "} [length $c 1e-4]]"
}
"#,
        ),
    },
    Specimen {
        name: "bug25890",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
restore /Users/alex/works/opencascade-dataset-7.9.0/brep/bug25890_f1.brep f1
restore /Users/alex/works/opencascade-dataset-7.9.0/brep/bug25890_f2.brep f2
mksurface s1 f1
mksurface s2 f2
set n [intersect res s1 s2]
puts "TRUTH:intersect.names:[join $n " | "]"
foreach c [lsort $n] {
  puts "TRUTH:$c.len:[string map {"\n" " "} [length $c 1e-6]]"
}
set log [bopcurves f1 f2 -2d]
puts "TRUTH:bop.log:[join [split $log "\n"] " | "]"
"#,
        ),
    },
    Specimen {
        name: "bug25952",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
restore /Users/alex/works/opencascade-dataset-7.9.0/brep/bug25952_shape.brep q
explode q
copy q_1 b1
copy q_2 b2
mksurface s1 b1
mksurface s2 b2
trimv s2t s2 0.24999939999991502 1
set n [intersect res s1 s2t]
puts "TRUTH:trim.names:[join $n " | "]"
foreach c [lsort $n] {
  puts "TRUTH:$c.len:[string map {"\n" " "} [length $c 1e-6]]"
}
set log [bopcurves b1 b2 -2d]
puts "TRUTH:bop.log:[join [split $log "\n"] " | "]"
"#,
        ),
    },
    Specimen {
        name: "bug29910",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
restore /Users/alex/works/opencascade-dataset-7.9.0/brep/bug29910_f1.brep f1
restore /Users/alex/works/opencascade-dataset-7.9.0/brep/bug29910_f2.brep f2
set log [bopcurves f1 f2 -2d]
puts "TRUTH:bop.log:[join [split $log "\n"] " | "]"
bsection result f1 f2
puts "TRUTH:nbshapes:[join [split [nbshapes result] "\n"] " | "]"
"#,
        ),
    },
    Specimen {
        name: "bug30082",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
cylinder s1 -106.471129473161 -64.3442185874231 -19.25 1 0 0 0 0 -1 0.25
cylinder s2 -124.971129473161 -67.0942185874231 -20.5 0 0 1 1 0 -0 3
set n [intersect res s1 s2 1.0e-4]
puts "TRUTH:count:[llength $n]"
foreach c [lsort $n] {
  mkedge e_$c $c
  baddobjects e_$c
}
bfillds
bbuild result
puts "TRUTH:nbshapes:[join [split [nbshapes result] "\n"] " | "]"
"#,
        ),
    },
    Specimen {
        name: "bug23176",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
restore /Users/alex/works/opencascade-dataset-7.9.0/brep/bug23176_surface1_draw.draw s1
restore /Users/alex/works/opencascade-dataset-7.9.0/brep/bug23176_surface2_draw.draw s2
set n [intersect res s1 s2]
puts "TRUTH:count:[llength $n]"
foreach c [lsort $n] {
  bounds $c u0 u1
  set aa [dval u0]; set bb [dval u1]
  cvalue $c $aa x0 y0 z0
  cvalue $c $bb x1 y1 z1
  puts "TRUTH:$c:[dval aa] [dval bb] p0=[dval x0] [dval y0] [dval z0] p1=[dval x1] [dval y1] [dval z1] len=[string map {"\n" " "} [length $c 1e-4]]"
}
foreach c [lsort $n] { mkedge e_$c $c; baddobjects e_$c }
bfillds
bbuild rw
puts "TRUTH:nbshapes:[join [split [nbshapes rw] "\n"] " | "]"
"#,
        ),
    },
    Specimen {
        name: "bug29972_3",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
torus s1 -127 84 100 0 0 -1 1 0 0 23 10
cylinder s2 -132 61.5500556793564 131 0 0 -1 1 0 0 10
set n [intersect res s1 s2 1.0e-4]
puts "TRUTH:count:[llength $n]"
foreach c [lsort $n] {
  puts "TRUTH:$c:[string map {"\n" " "} [length $c 1e-4]]"
}
"#,
        ),
    },
    Specimen {
        name: "bug29994",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
torus s1 185.793144150183 -13 70.9931441501827 0 -1 0 0 0 -1 27.0094480547676 0.25
restore /Users/alex/works/opencascade-dataset-7.9.0/geom/bug29994_s2.draw s2
set n [intersect res s1 s2 1.0e-4]
puts "TRUTH:count:[llength $n]"
foreach c [lsort $n] {
  bounds $c a b
  set aa [dval a]; set bb [dval b]
  cvalue $c $aa x0 y0 z0
  cvalue $c $bb x1 y1 z1
  puts "TRUTH:$c:[dval aa] [dval bb] p0=[dval x0] [dval y0] [dval z0] p1=[dval x1] [dval y1] [dval z1] len=[string map {"\n" " "} [length $c 1e-4]]"
}
# Sample the reference's arc interior (mid and quarter points) for the
# uv-side localization of the middle stretch.
set c [lindex [lsort $n] 0]
bounds $c a b
set aa [dval a]; set bb [dval b]
foreach t [list 0.2 0.35 0.5 0.65 0.8] {
  set tt [expr {$aa + ($bb - $aa) * $t}]
  cvalue $c $tt sx sy sz
  puts "TRUTH:mid.$t:[dval sx] [dval sy] [dval sz]"
}
"#,
        ),
    },
    Specimen {
        name: "bug567",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
restore /Users/alex/works/opencascade-dataset-7.9.0/geom/OCC567a.draw s1
restore /Users/alex/works/opencascade-dataset-7.9.0/geom/OCC567b.draw s2
set n [intersect res s1 s2]
puts "TRUTH:count.full:[llength $n]"
foreach c [lsort $n] {
  bounds $c a b
  set aa [dval a]; set bb [dval b]
  cvalue $c $aa x0 y0 z0
  cvalue $c $bb x1 y1 z1
  puts "TRUTH:full.$c:[dval aa] [dval bb] p0=[dval x0] [dval y0] [dval z0] p1=[dval x1] [dval y1] [dval z1] len=[string map {"\n" " "} [length $c 1e-4]]"
}
foreach c [lsort $n] { mkedge e_$c $c; baddobjects e_$c }
bfillds
bbuild rs
puts "TRUTH:rs.nbshapes:[join [split [nbshapes rs] "\n"] " | "]"
trim s1x s1 0 2*pi 0 2*pi/13
trim s2x s2 0 2*pi 0 2*pi/13
set m [intersect resx s1x s2x]
puts "TRUTH:count.trimmed:[llength $m]"
"#,
        ),
    },
    Specimen {
        name: "bug567_trim",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
restore /Users/alex/works/opencascade-dataset-7.9.0/geom/OCC567a.draw s1
restore /Users/alex/works/opencascade-dataset-7.9.0/geom/OCC567b.draw s2
trim s1x s1 0 2*pi 0 2*pi/13
trim s2x s2 0 2*pi 0 2*pi/13
set n [intersect res s1x s2x]
puts "TRUTH:count:[llength $n]"
catch {puts "TRUTH:xd.s1:[join [split [xdistcs res s1 0 1 100 2.0e-7] "\n"] " | "]"}
catch {puts "TRUTH:xd.s2:[join [split [xdistcs res s2 0 1 100 2.0e-7] "\n"] " | "]"}
catch {puts "TRUTH:xd.s1x:[join [split [xdistcs res s1x 0 1 100 2.0e-7] "\n"] " | "]"}
catch {puts "TRUTH:xd.s2x:[join [split [xdistcs res s2x 0 1 100 2.0e-7] "\n"] " | "]"}
foreach c [lsort $n] {
  bounds $c a b
  set aa [dval a]; set bb [dval b]
  cvalue $c $aa x0 y0 z0
  cvalue $c $bb x1 y1 z1
  puts "TRUTH:$c:[dval aa] [dval bb] p0=[dval x0] [dval y0] [dval z0] p1=[dval x1] [dval y1] [dval z1] len=[string map {"\n" " "} [length $c 1e-4]]"
}
"#,
        ),
    },
    Specimen {
        name: "bug24429",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
restore /Users/alex/works/opencascade-dataset-7.9.0/brep/bug24429_s1.draw s1
restore /Users/alex/works/opencascade-dataset-7.9.0/brep/bug24429_s2.draw s2
set n [intersect res s1 s2]
puts "TRUTH:count:[llength $n]"
foreach c [lsort $n] {
  bounds $c a b
  set aa [dval a]; set bb [dval b]
  cvalue $c $aa x0 y0 z0
  cvalue $c $bb x1 y1 z1
  puts "TRUTH:$c:[dval aa] [dval bb] p0=[dval x0] [dval y0] [dval z0] p1=[dval x1] [dval y1] [dval z1] len=[string map {"\n" " "} [length $c 1e-4]]"
}
"#,
        ),
    },
    Specimen {
        name: "bug27780",
        a: "",
        b: "",
        tol: None,
        prefix: "",
        surfaces: ("", ""),
        chain: Some(
            r#"
restore /Users/alex/works/opencascade-dataset-7.9.0/brep/buc60532a.brep p
restore /Users/alex/works/opencascade-dataset-7.9.0/brep/buc60532b.brep t1
explode t1 f
set log [bopcurves p t1_2 -2d -p 6.2406621764215551 0.23999999463558200 0.00034444887595448459 -5.0019657458625186]
puts "TRUTH:bop.log:[join [split $log "\n"] " | "]"
bounds c2d1_1 a b
puts "TRUTH:c2d1.bounds:[dval a] [dval b]"
2dcvalue c2d1_1 0 x0 y0 dx0 dy0
puts "TRUTH:c2d1.start:[dval x0] [dval y0]"
2dcvalue c2d1_1 1 x1 y1 dx1 dy1
puts "TRUTH:c2d1.end:[dval x1] [dval y1]"
puts "TRUTH:c2d1.dir:[dval dx1] [dval dy1]"
trim c c2d1_1 0 1
2dcvalue c 0 u0 v0
2dcvalue c 1 u1 v1 du dv
dset u01 u1-u0
dset v01 v1-v0
dset dot u01*du+v01*dv
puts "TRUTH:c.dot:[dval dot]"
"#,
        ),
    },
];

/// The captured reference truth of one specimen.
#[derive(serde::Serialize)]
struct Truth {
    specimen: &'static str,
    /// Whether the reference `intersect` completed without an error.
    done: bool,
    /// The result curves' names, in the reference's storage order.
    names: Vec<String>,
    /// Per name: the `whatis` type text, parameter bounds, and sample
    /// endpoints captured via `bounds` + `cvalue`.
    curves: BTreeMap<String, CurveTruth>,
    /// The chain specimens' verbatim `TRUTH:` facts (construction-chain
    /// probes: face orders, command counts, masses).
    #[serde(skip_serializing_if = "BTreeMap::is_empty", default)]
    facts: BTreeMap<String, String>,
}

#[derive(serde::Serialize)]
struct CurveTruth {
    whatis: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    bounds: Option<[f64; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    start: Option<[f64; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    mid: Option<[f64; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    end: Option<[f64; 3]>,
}

pub(crate) fn dataset_root() -> PathBuf {
    PathBuf::from(
        std::env::var("OCCT_DATA_DIR")
            .unwrap_or_else(|_| "/Users/alex/works/opencascade-dataset-7.9.0".to_string()),
    )
}

/// Runs one DRAWEXE session over the specimen script and returns the
/// stdout (the puts markers carry the truth; the interactive stdin
/// channel is the only one that carries dump output).
pub(crate) fn run_drawexe(
    drawexe: &Path,
    occt_root: &Path,
    script: &str,
    timeout: std::time::Duration,
) -> Result<String, String> {
    use std::io::Write;
    let mut child = Command::new(drawexe)
        .envs(occt_env(occt_root, drawexe))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .map_err(|e| format!("DRAWEXE spawn failed: {e}"))?;
    let mut stdin = child.stdin.take().ok_or("no stdin")?;
    let full = format!("{script}\nexit\n");
    stdin
        .write_all(full.as_bytes())
        .map_err(|e| format!("script write failed: {e}"))?;
    drop(stdin);
    // A reader thread drains stdout concurrently — polling without
    // reading deadlocks the child once the pipe fills and truncates the
    // capture (the bug21750 misread).
    let mut stdout = child.stdout.take().ok_or("no stdout")?;
    let reader = std::thread::spawn(move || {
        let mut buf = Vec::new();
        loop {
            let mut chunk = [0u8; 8192];
            match std::io::Read::read(&mut stdout, &mut chunk) {
                Ok(0) | Err(_) => break,
                Ok(n) => buf.extend_from_slice(&chunk[..n]),
            }
        }
        buf
    });
    // Poll with a hard kill: a hung reference command (an infinite
    // bounding box, a slow marching run) must not stall the probe.
    let started = std::time::Instant::now();
    loop {
        match child.try_wait().map_err(|e| e.to_string())? {
            Some(_) => {
                let bytes = reader
                    .join()
                    .map_err(|_| "reader thread failed".to_string())?;
                return Ok(String::from_utf8_lossy(&bytes).to_string());
            }
            None => {
                if started.elapsed() > timeout {
                    let _ = child.kill();
                    let _ = child.wait();
                    let _ = reader.join();
                    return Err("probe-intss: specimen timed out".to_string());
                }
                std::thread::sleep(std::time::Duration::from_millis(50));
            }
        }
    }
}

fn occt_env(occt_root: &Path, drawexe: &Path) -> Vec<(std::ffi::OsString, std::ffi::OsString)> {
    let mut envs = vec![(
        std::ffi::OsString::from("CASROOT"),
        std::ffi::OsString::from(occt_root),
    )];
    let resources = occt_root.join("resources");
    let resources = if resources.is_dir() {
        resources
    } else {
        occt_root.join("share/opencascade/resources")
    };
    envs.push((
        std::ffi::OsString::from("CSF_OCCTResourcePath"),
        std::ffi::OsString::from(&resources),
    ));
    envs.push((
        std::ffi::OsString::from("CSF_DrawPluginDefaults"),
        std::ffi::OsString::from(resources.join("DrawResources")),
    ));
    if let Some(bin) = drawexe.parent() {
        envs.push((
            std::ffi::OsString::from("PATH"),
            std::ffi::OsString::from(format!(
                "{}:{}",
                bin.display(),
                std::env::var("PATH").unwrap_or_default()
            )),
        ));
    }
    envs
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut occt_root = std::env::var("OCCT_SRC_ROOT").unwrap_or_default();
    let mut only: Option<String> = None;
    let mut timeout_secs: u64 = 30;
    let mut rest = args.iter();
    while let Some(arg) = rest.next() {
        if arg == "--occt-root" {
            occt_root = rest.next().cloned().unwrap_or_default();
        } else if arg == "--only" {
            only = rest.next().cloned();
        } else if arg == "--timeout" {
            timeout_secs = rest
                .next()
                .and_then(|v| v.parse::<u64>().ok())
                .unwrap_or(30);
        }
    }
    if occt_root.is_empty() {
        return Err("probe-intss: set OCCT_SRC_ROOT or pass --occt-root".to_string());
    }
    let Some(drawexe) = crate::audit_step::find_drawexe(Path::new(&occt_root)) else {
        return Err("probe-intss: no DRAWEXE under the OCCT root".to_string());
    };
    let dataset = dataset_root();
    for spec in &SPECIMENS {
        if let Some(want) = &only {
            if spec.name != want {
                continue;
            }
        }
        let mut script = String::from(
            "pload ALL
",
        );
        if let Some(chain) = spec.chain {
            // The chain form: the specimen script is the whole body; its
            // TRUTH: markers land in the JSON facts verbatim.
            script.push_str(chain);
            script.push('\n');
            if std::env::var_os("OCAD_PROBE_DUMP").is_some() {
                let dump = PathBuf::from("temp/intss-truth").join(format!("{}.tcl", spec.name));
                let _ = std::fs::write(&dump, &script);
            }
            let out = match run_drawexe(
                &drawexe,
                Path::new(&occt_root),
                &script,
                std::time::Duration::from_secs(timeout_secs),
            ) {
                Ok(out) => out,
                Err(e) => {
                    println!("probe-intss: {} SKIPPED ({e})", spec.name);
                    continue;
                }
            };
            let mut facts = BTreeMap::new();
            for line in out.lines() {
                if let Some(rest) = line.strip_prefix("TRUTH:") {
                    if let Some((key, text)) = rest.split_once(':') {
                        facts.insert(key.to_string(), text.to_string());
                    }
                }
            }
            if std::env::var_os("OCAD_PROBE_RAW").is_some() {
                println!("probe-intss: raw output ----\n{out}\n----");
            }
            println!("probe-intss: {} facts={:?}", spec.name, facts);
            let dir = PathBuf::from("temp/intss-truth");
            std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
            let truth = Truth {
                specimen: spec.name,
                done: !facts.is_empty(),
                names: Vec::new(),
                curves: BTreeMap::new(),
                facts,
            };
            let path = dir.join(format!("{}.json", spec.name));
            std::fs::write(
                &path,
                serde_json::to_string_pretty(&truth).map_err(|e| e.to_string())?,
            )
            .map_err(|e| e.to_string())?;
            continue;
        }
        script.push_str(spec.prefix);
        if !spec.a.is_empty() {
            let find = |name: &str| -> Option<PathBuf> {
                for dir in ["", "geom", "brep"] {
                    let candidate = dataset.join(dir).join(name);
                    if candidate.is_file() {
                        return Some(candidate);
                    }
                }
                None
            };
            let pa = find(spec.a)
                .ok_or_else(|| format!("probe-intss: {} not in the dataset", spec.a))?;
            let pb = find(spec.b)
                .ok_or_else(|| format!("probe-intss: {} not in the dataset", spec.b))?;
            script.push_str(&format!(
                "restore [file join {}] s1
restore [file join {}] s2
",
                pa.display(),
                pb.display()
            ));
        }
        let tol_arg = spec.tol.map(|t| format!(" {t}")).unwrap_or_default();
        script.push_str(&format!(
            "intersect r {} {}{tol_arg}\n",
            spec.surfaces.0, spec.surfaces.1
        ));
        // The truth markers: the stored result names, their types, and
        // their dump bounds.
        script.push_str(
            "set names {}\nforeach v [lsort [info vars r*]] { if { $v eq \"r\" || [string match \"r_*\" $v] } { lappend names $v } }\nputs \"NBBEGIN:[llength $names]\"\n",
        );
        script.push_str(
            "foreach v $names {\n  if {[catch {whatis $v} w] == 0} {\n    puts \"TYPE:$v:$w\"\n    if {[catch {bounds $v u1 u2} ] == 0} {\n      set uu1 [dval u1]; set uu2 [dval u2]\n      puts \"BOUNDS:$v:$uu1 $uu2\"\n      if {abs($uu1) < 1e50 && abs($uu2) < 1e50} {\n        set um [expr {0.5*($uu1+$uu2)}]\n        if {[catch {cvalue $v $uu1 x0 y0 z0; cvalue $v $um xm ym zm; cvalue $v $uu2 x1 y1 z1}] == 0} {\n          puts \"PTS:$v:[dval x0] [dval y0] [dval z0] [dval xm] [dval ym] [dval zm] [dval x1] [dval y1] [dval z1]\"\n        }\n      }\n    }\n  }\n}\n",
        );
        script.push_str("puts \"NBEND\"\n");
        if std::env::var_os("OCAD_PROBE_DUMP").is_some() {
            let dump = PathBuf::from("temp/intss-truth").join(format!("{}.tcl", spec.name));
            let _ = std::fs::write(&dump, &script);
        }
        let out = match run_drawexe(
            &drawexe,
            Path::new(&occt_root),
            &script,
            std::time::Duration::from_secs(timeout_secs),
        ) {
            Ok(out) => out,
            Err(e) => {
                println!("probe-intss: {} SKIPPED ({e})", spec.name);
                continue;
            }
        };
        let mut truth = Truth {
            specimen: spec.name,
            done: !out.contains("No intersections found"),
            names: Vec::new(),
            curves: BTreeMap::new(),
            facts: BTreeMap::new(),
        };
        let mut lines = out.lines();
        while let Some(line) = lines.next() {
            if let Some(rest) = line.strip_prefix("NBBEGIN:") {
                let n: usize = rest.trim().parse().unwrap_or(0);
                let _ = n;
                for line in lines.by_ref() {
                    if line.starts_with("NBEND") {
                        break;
                    }
                    if let Some(t) = line.strip_prefix("TYPE:") {
                        if let Some((name, whatis)) = t.split_once(':') {
                            truth.names.push(name.to_string());
                            truth.curves.insert(
                                name.to_string(),
                                CurveTruth {
                                    whatis: whatis.to_string(),
                                    bounds: None,
                                    start: None,
                                    mid: None,
                                    end: None,
                                },
                            );
                        }
                    } else if let Some(b) = line.strip_prefix("BOUNDS:") {
                        if let Some((name, vals)) = b.split_once(':') {
                            let nums: Vec<f64> = vals
                                .split_whitespace()
                                .filter_map(|s| s.parse().ok())
                                .collect();
                            if nums.len() == 2 {
                                if let Some(entry) = truth.curves.get_mut(name) {
                                    entry.bounds = Some([nums[0], nums[1]]);
                                }
                            }
                        }
                    } else if let Some(p) = line.strip_prefix("PTS:") {
                        if let Some((name, vals)) = p.split_once(':') {
                            let nums: Vec<f64> = vals
                                .split_whitespace()
                                .filter_map(|s| s.parse().ok())
                                .collect();
                            if nums.len() == 9 {
                                if let Some(entry) = truth.curves.get_mut(name) {
                                    entry.start = Some([nums[0], nums[1], nums[2]]);
                                    entry.mid = Some([nums[3], nums[4], nums[5]]);
                                    entry.end = Some([nums[6], nums[7], nums[8]]);
                                }
                            }
                        }
                    }
                }
            }
        }
        println!(
            "probe-intss: {} done={} nb={} names={:?}",
            spec.name,
            truth.done,
            truth.names.len(),
            truth.names
        );
        let dir = PathBuf::from("temp/intss-truth");
        std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
        let path = dir.join(format!("{}.json", spec.name));
        std::fs::write(
            &path,
            serde_json::to_string_pretty(&truth).map_err(|e| e.to_string())?,
        )
        .map_err(|e| e.to_string())?;
    }
    println!("probe-intss: specimen file(s) under temp/intss-truth/");
    Ok(())
}
