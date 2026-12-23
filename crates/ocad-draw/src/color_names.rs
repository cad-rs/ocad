//! Standard named colour table and nearest-name lookup.
//!
//! The table lists the reference colour names in enumeration order with
//! their sRGB and linear RGB components. The reader assigns a name to a
//! stored colour by squared-distance search in sRGB, taking the first
//! table entry on ties.

#[derive(Clone, Copy)]
pub(crate) struct StandardColour {
    pub name: &'static str,
    pub srgb: [f32; 3],
    pub linear: [f32; 3],
}

pub(crate) const STANDARD_COLOURS: &[StandardColour] = &[
    StandardColour {
        name: "BLACK",
        srgb: [0.000000, 0.000000, 0.000000],
        linear: [0.000000, 0.000000, 0.000000],
    },
    StandardColour {
        name: "MATRABLUE",
        srgb: [0.000000, 0.000000, 0.750000],
        linear: [0.000000, 0.000000, 0.522522],
    },
    StandardColour {
        name: "MATRAGRAY",
        srgb: [0.600000, 0.600000, 0.600000],
        linear: [0.318547, 0.318547, 0.318547],
    },
    StandardColour {
        name: "ALICEBLUE",
        srgb: [0.941176, 0.972549, 1.000000],
        linear: [0.871366, 0.938686, 1.000000],
    },
    StandardColour {
        name: "ANTIQUEWHITE",
        srgb: [0.980392, 0.921569, 0.843137],
        linear: [0.955973, 0.830771, 0.679542],
    },
    StandardColour {
        name: "ANTIQUEWHITE1",
        srgb: [1.000000, 0.937255, 0.858824],
        linear: [1.000000, 0.863158, 0.708377],
    },
    StandardColour {
        name: "ANTIQUEWHITE2",
        srgb: [0.933333, 0.874510, 0.800000],
        linear: [0.854992, 0.737911, 0.603827],
    },
    StandardColour {
        name: "ANTIQUEWHITE3",
        srgb: [0.803922, 0.752941, 0.690196],
        linear: [0.610496, 0.527115, 0.434154],
    },
    StandardColour {
        name: "ANTIQUEWHITE4",
        srgb: [0.545098, 0.513725, 0.470588],
        linear: [0.258183, 0.226965, 0.187821],
    },
    StandardColour {
        name: "AQUAMARINE1",
        srgb: [0.498039, 1.000000, 0.831373],
        linear: [0.212231, 1.000000, 0.658376],
    },
    StandardColour {
        name: "AQUAMARINE2",
        srgb: [0.462745, 0.933333, 0.776471],
        linear: [0.181164, 0.854992, 0.564712],
    },
    StandardColour {
        name: "AQUAMARINE4",
        srgb: [0.270588, 0.545098, 0.454902],
        linear: [0.059511, 0.258183, 0.174647],
    },
    StandardColour {
        name: "AZURE",
        srgb: [0.941176, 1.000000, 1.000000],
        linear: [0.871366, 1.000000, 1.000000],
    },
    StandardColour {
        name: "AZURE2",
        srgb: [0.878431, 0.933333, 0.933333],
        linear: [0.745404, 0.854992, 0.854992],
    },
    StandardColour {
        name: "AZURE3",
        srgb: [0.756863, 0.803922, 0.803922],
        linear: [0.533277, 0.610496, 0.610496],
    },
    StandardColour {
        name: "AZURE4",
        srgb: [0.513725, 0.545098, 0.545098],
        linear: [0.226965, 0.258183, 0.258183],
    },
    StandardColour {
        name: "BEIGE",
        srgb: [0.960784, 0.960784, 0.862745],
        linear: [0.913098, 0.913098, 0.715693],
    },
    StandardColour {
        name: "BISQUE",
        srgb: [1.000000, 0.894118, 0.768627],
        linear: [1.000000, 0.775823, 0.552011],
    },
    StandardColour {
        name: "BISQUE2",
        srgb: [0.933333, 0.835294, 0.717647],
        linear: [0.854992, 0.665387, 0.473531],
    },
    StandardColour {
        name: "BISQUE3",
        srgb: [0.803922, 0.717647, 0.619608],
        linear: [0.610496, 0.473531, 0.341915],
    },
    StandardColour {
        name: "BISQUE4",
        srgb: [0.545098, 0.490196, 0.419608],
        linear: [0.258183, 0.205079, 0.147027],
    },
    StandardColour {
        name: "BLANCHEDALMOND",
        srgb: [1.000000, 0.921569, 0.803922],
        linear: [1.000000, 0.830771, 0.610496],
    },
    StandardColour {
        name: "BLUE",
        srgb: [0.000000, 0.000000, 1.000000],
        linear: [0.000000, 0.000000, 1.000000],
    },
    StandardColour {
        name: "BLUE2",
        srgb: [0.000000, 0.000000, 0.933333],
        linear: [0.000000, 0.000000, 0.854992],
    },
    StandardColour {
        name: "BLUE3",
        srgb: [0.000000, 0.000000, 0.803922],
        linear: [0.000000, 0.000000, 0.610496],
    },
    StandardColour {
        name: "BLUE4",
        srgb: [0.000000, 0.000000, 0.545098],
        linear: [0.000000, 0.000000, 0.258183],
    },
    StandardColour {
        name: "BLUEVIOLET",
        srgb: [0.541176, 0.168627, 0.886275],
        linear: [0.254152, 0.024158, 0.760525],
    },
    StandardColour {
        name: "BROWN",
        srgb: [0.647059, 0.164706, 0.164706],
        linear: [0.376262, 0.023153, 0.023153],
    },
    StandardColour {
        name: "BROWN1",
        srgb: [1.000000, 0.250980, 0.250980],
        linear: [1.000000, 0.051269, 0.051269],
    },
    StandardColour {
        name: "BROWN2",
        srgb: [0.933333, 0.231373, 0.231373],
        linear: [0.854992, 0.043735, 0.043735],
    },
    StandardColour {
        name: "BROWN3",
        srgb: [0.803922, 0.200000, 0.200000],
        linear: [0.610496, 0.033105, 0.033105],
    },
    StandardColour {
        name: "BROWN4",
        srgb: [0.545098, 0.137255, 0.137255],
        linear: [0.258183, 0.016807, 0.016807],
    },
    StandardColour {
        name: "BURLYWOOD",
        srgb: [0.870588, 0.721569, 0.529412],
        linear: [0.730460, 0.479321, 0.242281],
    },
    StandardColour {
        name: "BURLYWOOD1",
        srgb: [1.000000, 0.827451, 0.607843],
        linear: [1.000000, 0.651406, 0.327778],
    },
    StandardColour {
        name: "BURLYWOOD2",
        srgb: [0.933333, 0.772549, 0.568627],
        linear: [0.854992, 0.558340, 0.283148],
    },
    StandardColour {
        name: "BURLYWOOD3",
        srgb: [0.803922, 0.666667, 0.490196],
        linear: [0.610496, 0.401978, 0.205079],
    },
    StandardColour {
        name: "BURLYWOOD4",
        srgb: [0.545098, 0.450980, 0.333333],
        linear: [0.258183, 0.171441, 0.090842],
    },
    StandardColour {
        name: "CADETBLUE",
        srgb: [0.372549, 0.619608, 0.627451],
        linear: [0.114435, 0.341915, 0.351533],
    },
    StandardColour {
        name: "CADETBLUE1",
        srgb: [0.596078, 0.960784, 1.000000],
        linear: [0.313988, 0.913098, 1.000000],
    },
    StandardColour {
        name: "CADETBLUE2",
        srgb: [0.556863, 0.898039, 0.933333],
        linear: [0.270498, 0.783537, 0.854992],
    },
    StandardColour {
        name: "CADETBLUE3",
        srgb: [0.478431, 0.772549, 0.803922],
        linear: [0.194617, 0.558340, 0.610496],
    },
    StandardColour {
        name: "CADETBLUE4",
        srgb: [0.325490, 0.525490, 0.545098],
        linear: [0.086500, 0.238397, 0.258183],
    },
    StandardColour {
        name: "CHARTREUSE",
        srgb: [0.498039, 1.000000, 0.000000],
        linear: [0.212231, 1.000000, 0.000000],
    },
    StandardColour {
        name: "CHARTREUSE2",
        srgb: [0.462745, 0.933333, 0.000000],
        linear: [0.181164, 0.854992, 0.000000],
    },
    StandardColour {
        name: "CHARTREUSE3",
        srgb: [0.400000, 0.803922, 0.000000],
        linear: [0.132868, 0.610496, 0.000000],
    },
    StandardColour {
        name: "CHARTREUSE4",
        srgb: [0.270588, 0.545098, 0.000000],
        linear: [0.059511, 0.258183, 0.000000],
    },
    StandardColour {
        name: "CHOCOLATE",
        srgb: [0.823529, 0.411765, 0.117647],
        linear: [0.644479, 0.141264, 0.012983],
    },
    StandardColour {
        name: "CHOCOLATE1",
        srgb: [1.000000, 0.498039, 0.141176],
        linear: [1.000000, 0.212231, 0.017642],
    },
    StandardColour {
        name: "CHOCOLATE2",
        srgb: [0.933333, 0.462745, 0.129412],
        linear: [0.854992, 0.181164, 0.015209],
    },
    StandardColour {
        name: "CHOCOLATE3",
        srgb: [0.803922, 0.400000, 0.113725],
        linear: [0.610496, 0.132868, 0.012286],
    },
    StandardColour {
        name: "CHOCOLATE4",
        srgb: [0.545098, 0.270588, 0.074510],
        linear: [0.258183, 0.059511, 0.006512],
    },
    StandardColour {
        name: "CORAL",
        srgb: [1.000000, 0.498039, 0.313725],
        linear: [1.000000, 0.212231, 0.080220],
    },
    StandardColour {
        name: "CORAL1",
        srgb: [1.000000, 0.447059, 0.337255],
        linear: [1.000000, 0.168270, 0.093059],
    },
    StandardColour {
        name: "CORAL2",
        srgb: [0.933333, 0.415686, 0.313725],
        linear: [0.854992, 0.144128, 0.080220],
    },
    StandardColour {
        name: "CORAL3",
        srgb: [0.803922, 0.356863, 0.270588],
        linear: [0.610496, 0.104617, 0.059511],
    },
    StandardColour {
        name: "CORAL4",
        srgb: [0.545098, 0.243137, 0.184314],
        linear: [0.258183, 0.048172, 0.028426],
    },
    StandardColour {
        name: "CORNFLOWERBLUE",
        srgb: [0.392157, 0.584314, 0.929412],
        linear: [0.127438, 0.300544, 0.846874],
    },
    StandardColour {
        name: "CORNSILK1",
        srgb: [1.000000, 0.972549, 0.862745],
        linear: [1.000000, 0.938686, 0.715693],
    },
    StandardColour {
        name: "CORNSILK2",
        srgb: [0.933333, 0.909804, 0.803922],
        linear: [0.854992, 0.806952, 0.610496],
    },
    StandardColour {
        name: "CORNSILK3",
        srgb: [0.803922, 0.784314, 0.694118],
        linear: [0.610496, 0.577581, 0.439658],
    },
    StandardColour {
        name: "CORNSILK4",
        srgb: [0.545098, 0.533333, 0.470588],
        linear: [0.258183, 0.246201, 0.187821],
    },
    StandardColour {
        name: "CYAN",
        srgb: [0.000000, 1.000000, 1.000000],
        linear: [0.000000, 1.000000, 1.000000],
    },
    StandardColour {
        name: "CYAN2",
        srgb: [0.000000, 0.933333, 0.933333],
        linear: [0.000000, 0.854992, 0.854992],
    },
    StandardColour {
        name: "CYAN3",
        srgb: [0.000000, 0.803922, 0.803922],
        linear: [0.000000, 0.610496, 0.610496],
    },
    StandardColour {
        name: "CYAN4",
        srgb: [0.000000, 0.545098, 0.545098],
        linear: [0.000000, 0.258183, 0.258183],
    },
    StandardColour {
        name: "DARKGOLDENROD",
        srgb: [0.721569, 0.525490, 0.043137],
        linear: [0.479321, 0.238397, 0.003347],
    },
    StandardColour {
        name: "DARKGOLDENROD1",
        srgb: [1.000000, 0.725490, 0.058824],
        linear: [1.000000, 0.485150, 0.004777],
    },
    StandardColour {
        name: "DARKGOLDENROD2",
        srgb: [0.933333, 0.678431, 0.054902],
        linear: [0.854992, 0.417885, 0.004391],
    },
    StandardColour {
        name: "DARKGOLDENROD3",
        srgb: [0.803922, 0.584314, 0.047059],
        linear: [0.610496, 0.300544, 0.003677],
    },
    StandardColour {
        name: "DARKGOLDENROD4",
        srgb: [0.545098, 0.396078, 0.031373],
        linear: [0.258183, 0.130136, 0.002428],
    },
    StandardColour {
        name: "DARKGREEN",
        srgb: [0.000000, 0.392157, 0.000000],
        linear: [0.000000, 0.127438, 0.000000],
    },
    StandardColour {
        name: "DARKKHAKI",
        srgb: [0.741176, 0.717647, 0.419608],
        linear: [0.508881, 0.473531, 0.147027],
    },
    StandardColour {
        name: "DARKOLIVEGREEN",
        srgb: [0.333333, 0.419608, 0.184314],
        linear: [0.090842, 0.147027, 0.028426],
    },
    StandardColour {
        name: "DARKOLIVEGREEN1",
        srgb: [0.792157, 1.000000, 0.439216],
        linear: [0.590619, 1.000000, 0.162030],
    },
    StandardColour {
        name: "DARKOLIVEGREEN2",
        srgb: [0.737255, 0.933333, 0.407843],
        linear: [0.502887, 0.854992, 0.138432],
    },
    StandardColour {
        name: "DARKOLIVEGREEN3",
        srgb: [0.635294, 0.803922, 0.352941],
        linear: [0.361307, 0.610496, 0.102242],
    },
    StandardColour {
        name: "DARKOLIVEGREEN4",
        srgb: [0.431373, 0.545098, 0.239216],
        linear: [0.155927, 0.258183, 0.046665],
    },
    StandardColour {
        name: "DARKORANGE",
        srgb: [1.000000, 0.549020, 0.000000],
        linear: [1.000000, 0.262251, 0.000000],
    },
    StandardColour {
        name: "DARKORANGE1",
        srgb: [1.000000, 0.498039, 0.000000],
        linear: [1.000000, 0.212231, 0.000000],
    },
    StandardColour {
        name: "DARKORANGE2",
        srgb: [0.933333, 0.462745, 0.000000],
        linear: [0.854992, 0.181164, 0.000000],
    },
    StandardColour {
        name: "DARKORANGE3",
        srgb: [0.803922, 0.400000, 0.000000],
        linear: [0.610496, 0.132868, 0.000000],
    },
    StandardColour {
        name: "DARKORANGE4",
        srgb: [0.545098, 0.270588, 0.000000],
        linear: [0.258183, 0.059511, 0.000000],
    },
    StandardColour {
        name: "DARKORCHID",
        srgb: [0.600000, 0.196078, 0.800000],
        linear: [0.318547, 0.031896, 0.603827],
    },
    StandardColour {
        name: "DARKORCHID1",
        srgb: [0.749020, 0.243137, 1.000000],
        linear: [0.520996, 0.048172, 1.000000],
    },
    StandardColour {
        name: "DARKORCHID2",
        srgb: [0.698039, 0.227451, 0.933333],
        linear: [0.445201, 0.042311, 0.854992],
    },
    StandardColour {
        name: "DARKORCHID3",
        srgb: [0.603922, 0.196078, 0.803922],
        linear: [0.323144, 0.031896, 0.610496],
    },
    StandardColour {
        name: "DARKORCHID4",
        srgb: [0.407843, 0.133333, 0.545098],
        linear: [0.138432, 0.015996, 0.258183],
    },
    StandardColour {
        name: "DARKSALMON",
        srgb: [0.913725, 0.588235, 0.478431],
        linear: [0.814846, 0.304987, 0.194617],
    },
    StandardColour {
        name: "DARKSEAGREEN",
        srgb: [0.560784, 0.737255, 0.560784],
        linear: [0.274677, 0.502887, 0.274677],
    },
    StandardColour {
        name: "DARKSEAGREEN1",
        srgb: [0.756863, 1.000000, 0.756863],
        linear: [0.533277, 1.000000, 0.533277],
    },
    StandardColour {
        name: "DARKSEAGREEN2",
        srgb: [0.705882, 0.933333, 0.705882],
        linear: [0.456411, 0.854992, 0.456411],
    },
    StandardColour {
        name: "DARKSEAGREEN3",
        srgb: [0.607843, 0.803922, 0.607843],
        linear: [0.327778, 0.610496, 0.327778],
    },
    StandardColour {
        name: "DARKSEAGREEN4",
        srgb: [0.411765, 0.545098, 0.411765],
        linear: [0.141264, 0.258183, 0.141264],
    },
    StandardColour {
        name: "DARKSLATEBLUE",
        srgb: [0.282353, 0.239216, 0.545098],
        linear: [0.064803, 0.046665, 0.258183],
    },
    StandardColour {
        name: "DARKSLATEGRAY1",
        srgb: [0.592157, 1.000000, 1.000000],
        linear: [0.309469, 1.000000, 1.000000],
    },
    StandardColour {
        name: "DARKSLATEGRAY2",
        srgb: [0.552941, 0.933333, 0.933333],
        linear: [0.266355, 0.854992, 0.854992],
    },
    StandardColour {
        name: "DARKSLATEGRAY3",
        srgb: [0.474510, 0.803922, 0.803922],
        linear: [0.191202, 0.610496, 0.610496],
    },
    StandardColour {
        name: "DARKSLATEGRAY4",
        srgb: [0.321569, 0.545098, 0.545098],
        linear: [0.084376, 0.258183, 0.258183],
    },
    StandardColour {
        name: "DARKSLATEGRAY",
        srgb: [0.184314, 0.309804, 0.309804],
        linear: [0.028426, 0.078187, 0.078187],
    },
    StandardColour {
        name: "DARKTURQUOISE",
        srgb: [0.000000, 0.807843, 0.819608],
        linear: [0.000000, 0.617206, 0.637597],
    },
    StandardColour {
        name: "DARKVIOLET",
        srgb: [0.580392, 0.000000, 0.827451],
        linear: [0.296138, 0.000000, 0.651406],
    },
    StandardColour {
        name: "DEEPPINK",
        srgb: [1.000000, 0.078431, 0.576471],
        linear: [1.000000, 0.006995, 0.291771],
    },
    StandardColour {
        name: "DEEPPINK2",
        srgb: [0.933333, 0.070588, 0.537255],
        linear: [0.854992, 0.006049, 0.250158],
    },
    StandardColour {
        name: "DEEPPINK3",
        srgb: [0.803922, 0.062745, 0.462745],
        linear: [0.610496, 0.005182, 0.181164],
    },
    StandardColour {
        name: "DEEPPINK4",
        srgb: [0.545098, 0.039216, 0.313725],
        linear: [0.258183, 0.003035, 0.080220],
    },
    StandardColour {
        name: "DEEPSKYBLUE1",
        srgb: [0.000000, 0.749020, 1.000000],
        linear: [0.000000, 0.520996, 1.000000],
    },
    StandardColour {
        name: "DEEPSKYBLUE2",
        srgb: [0.000000, 0.698039, 0.933333],
        linear: [0.000000, 0.445201, 0.854992],
    },
    StandardColour {
        name: "DEEPSKYBLUE3",
        srgb: [0.000000, 0.603922, 0.803922],
        linear: [0.000000, 0.323144, 0.610496],
    },
    StandardColour {
        name: "DEEPSKYBLUE4",
        srgb: [0.000000, 0.407843, 0.545098],
        linear: [0.000000, 0.138432, 0.258183],
    },
    StandardColour {
        name: "DODGERBLUE1",
        srgb: [0.117647, 0.564706, 1.000000],
        linear: [0.012983, 0.278894, 1.000000],
    },
    StandardColour {
        name: "DODGERBLUE2",
        srgb: [0.109804, 0.525490, 0.933333],
        linear: [0.011612, 0.238397, 0.854992],
    },
    StandardColour {
        name: "DODGERBLUE3",
        srgb: [0.094118, 0.454902, 0.803922],
        linear: [0.009134, 0.174647, 0.610496],
    },
    StandardColour {
        name: "DODGERBLUE4",
        srgb: [0.062745, 0.305882, 0.545098],
        linear: [0.005182, 0.076185, 0.258183],
    },
    StandardColour {
        name: "FIREBRICK",
        srgb: [0.698039, 0.133333, 0.133333],
        linear: [0.445201, 0.015996, 0.015996],
    },
    StandardColour {
        name: "FIREBRICK1",
        srgb: [1.000000, 0.188235, 0.188235],
        linear: [1.000000, 0.029557, 0.029557],
    },
    StandardColour {
        name: "FIREBRICK2",
        srgb: [0.933333, 0.172549, 0.172549],
        linear: [0.854992, 0.025187, 0.025187],
    },
    StandardColour {
        name: "FIREBRICK3",
        srgb: [0.803922, 0.149020, 0.149020],
        linear: [0.610496, 0.019382, 0.019382],
    },
    StandardColour {
        name: "FIREBRICK4",
        srgb: [0.545098, 0.101961, 0.101961],
        linear: [0.258183, 0.010330, 0.010330],
    },
    StandardColour {
        name: "FLORALWHITE",
        srgb: [1.000000, 0.980392, 0.941176],
        linear: [1.000000, 0.955973, 0.871366],
    },
    StandardColour {
        name: "FORESTGREEN",
        srgb: [0.133333, 0.545098, 0.133333],
        linear: [0.015996, 0.258183, 0.015996],
    },
    StandardColour {
        name: "GAINSBORO",
        srgb: [0.862745, 0.862745, 0.862745],
        linear: [0.715693, 0.715693, 0.715693],
    },
    StandardColour {
        name: "GHOSTWHITE",
        srgb: [0.972549, 0.972549, 1.000000],
        linear: [0.938686, 0.938686, 1.000000],
    },
    StandardColour {
        name: "GOLD",
        srgb: [1.000000, 0.843137, 0.000000],
        linear: [1.000000, 0.679542, 0.000000],
    },
    StandardColour {
        name: "GOLD2",
        srgb: [0.933333, 0.788235, 0.000000],
        linear: [0.854992, 0.584078, 0.000000],
    },
    StandardColour {
        name: "GOLD3",
        srgb: [0.803922, 0.678431, 0.000000],
        linear: [0.610496, 0.417885, 0.000000],
    },
    StandardColour {
        name: "GOLD4",
        srgb: [0.545098, 0.458824, 0.000000],
        linear: [0.258183, 0.177889, 0.000000],
    },
    StandardColour {
        name: "GOLDENROD",
        srgb: [0.854902, 0.647059, 0.125490],
        linear: [0.701102, 0.376262, 0.014444],
    },
    StandardColour {
        name: "GOLDENROD1",
        srgb: [1.000000, 0.756863, 0.145098],
        linear: [1.000000, 0.533277, 0.018500],
    },
    StandardColour {
        name: "GOLDENROD2",
        srgb: [0.933333, 0.705882, 0.133333],
        linear: [0.854992, 0.456411, 0.015996],
    },
    StandardColour {
        name: "GOLDENROD3",
        srgb: [0.803922, 0.607843, 0.113725],
        linear: [0.610496, 0.327778, 0.012286],
    },
    StandardColour {
        name: "GOLDENROD4",
        srgb: [0.545098, 0.411765, 0.078431],
        linear: [0.258183, 0.141264, 0.006995],
    },
    StandardColour {
        name: "GRAY",
        srgb: [0.752941, 0.752941, 0.752941],
        linear: [0.527115, 0.527115, 0.527115],
    },
    StandardColour {
        name: "GRAY0",
        srgb: [0.000000, 0.000000, 0.000000],
        linear: [0.000000, 0.000000, 0.000000],
    },
    StandardColour {
        name: "GRAY1",
        srgb: [0.011765, 0.011765, 0.011765],
        linear: [0.000911, 0.000911, 0.000911],
    },
    StandardColour {
        name: "GRAY2",
        srgb: [0.019608, 0.019608, 0.019608],
        linear: [0.001518, 0.001518, 0.001518],
    },
    StandardColour {
        name: "GRAY3",
        srgb: [0.031373, 0.031373, 0.031373],
        linear: [0.002428, 0.002428, 0.002428],
    },
    StandardColour {
        name: "GRAY4",
        srgb: [0.039216, 0.039216, 0.039216],
        linear: [0.003035, 0.003035, 0.003035],
    },
    StandardColour {
        name: "GRAY5",
        srgb: [0.050980, 0.050980, 0.050980],
        linear: [0.004025, 0.004025, 0.004025],
    },
    StandardColour {
        name: "GRAY6",
        srgb: [0.058824, 0.058824, 0.058824],
        linear: [0.004777, 0.004777, 0.004777],
    },
    StandardColour {
        name: "GRAY7",
        srgb: [0.070588, 0.070588, 0.070588],
        linear: [0.006049, 0.006049, 0.006049],
    },
    StandardColour {
        name: "GRAY8",
        srgb: [0.078431, 0.078431, 0.078431],
        linear: [0.006995, 0.006995, 0.006995],
    },
    StandardColour {
        name: "GRAY9",
        srgb: [0.090196, 0.090196, 0.090196],
        linear: [0.008568, 0.008568, 0.008568],
    },
    StandardColour {
        name: "GRAY10",
        srgb: [0.101961, 0.101961, 0.101961],
        linear: [0.010330, 0.010330, 0.010330],
    },
    StandardColour {
        name: "GRAY11",
        srgb: [0.109804, 0.109804, 0.109804],
        linear: [0.011612, 0.011612, 0.011612],
    },
    StandardColour {
        name: "GRAY12",
        srgb: [0.121569, 0.121569, 0.121569],
        linear: [0.013702, 0.013702, 0.013702],
    },
    StandardColour {
        name: "GRAY13",
        srgb: [0.129412, 0.129412, 0.129412],
        linear: [0.015209, 0.015209, 0.015209],
    },
    StandardColour {
        name: "GRAY14",
        srgb: [0.141176, 0.141176, 0.141176],
        linear: [0.017642, 0.017642, 0.017642],
    },
    StandardColour {
        name: "GRAY15",
        srgb: [0.149020, 0.149020, 0.149020],
        linear: [0.019382, 0.019382, 0.019382],
    },
    StandardColour {
        name: "GRAY16",
        srgb: [0.160784, 0.160784, 0.160784],
        linear: [0.022174, 0.022174, 0.022174],
    },
    StandardColour {
        name: "GRAY17",
        srgb: [0.168627, 0.168627, 0.168627],
        linear: [0.024158, 0.024158, 0.024158],
    },
    StandardColour {
        name: "GRAY18",
        srgb: [0.180392, 0.180392, 0.180392],
        linear: [0.027321, 0.027321, 0.027321],
    },
    StandardColour {
        name: "GRAY19",
        srgb: [0.188235, 0.188235, 0.188235],
        linear: [0.029557, 0.029557, 0.029557],
    },
    StandardColour {
        name: "GRAY20",
        srgb: [0.200000, 0.200000, 0.200000],
        linear: [0.033105, 0.033105, 0.033105],
    },
    StandardColour {
        name: "GRAY21",
        srgb: [0.211765, 0.211765, 0.211765],
        linear: [0.036890, 0.036890, 0.036890],
    },
    StandardColour {
        name: "GRAY22",
        srgb: [0.219608, 0.219608, 0.219608],
        linear: [0.039546, 0.039546, 0.039546],
    },
    StandardColour {
        name: "GRAY23",
        srgb: [0.231373, 0.231373, 0.231373],
        linear: [0.043735, 0.043735, 0.043735],
    },
    StandardColour {
        name: "GRAY24",
        srgb: [0.239216, 0.239216, 0.239216],
        linear: [0.046665, 0.046665, 0.046665],
    },
    StandardColour {
        name: "GRAY25",
        srgb: [0.250980, 0.250980, 0.250980],
        linear: [0.051269, 0.051269, 0.051269],
    },
    StandardColour {
        name: "GRAY26",
        srgb: [0.258824, 0.258824, 0.258824],
        linear: [0.054480, 0.054480, 0.054480],
    },
    StandardColour {
        name: "GRAY27",
        srgb: [0.270588, 0.270588, 0.270588],
        linear: [0.059511, 0.059511, 0.059511],
    },
    StandardColour {
        name: "GRAY28",
        srgb: [0.278431, 0.278431, 0.278431],
        linear: [0.063010, 0.063010, 0.063010],
    },
    StandardColour {
        name: "GRAY29",
        srgb: [0.290196, 0.290196, 0.290196],
        linear: [0.068478, 0.068478, 0.068478],
    },
    StandardColour {
        name: "GRAY30",
        srgb: [0.301961, 0.301961, 0.301961],
        linear: [0.074214, 0.074214, 0.074214],
    },
    StandardColour {
        name: "GRAY31",
        srgb: [0.309804, 0.309804, 0.309804],
        linear: [0.078187, 0.078187, 0.078187],
    },
    StandardColour {
        name: "GRAY32",
        srgb: [0.321569, 0.321569, 0.321569],
        linear: [0.084376, 0.084376, 0.084376],
    },
    StandardColour {
        name: "GRAY33",
        srgb: [0.329412, 0.329412, 0.329412],
        linear: [0.088656, 0.088656, 0.088656],
    },
    StandardColour {
        name: "GRAY34",
        srgb: [0.341176, 0.341176, 0.341176],
        linear: [0.095307, 0.095307, 0.095307],
    },
    StandardColour {
        name: "GRAY35",
        srgb: [0.349020, 0.349020, 0.349020],
        linear: [0.099899, 0.099899, 0.099899],
    },
    StandardColour {
        name: "GRAY36",
        srgb: [0.360784, 0.360784, 0.360784],
        linear: [0.107023, 0.107023, 0.107023],
    },
    StandardColour {
        name: "GRAY37",
        srgb: [0.368627, 0.368627, 0.368627],
        linear: [0.111932, 0.111932, 0.111932],
    },
    StandardColour {
        name: "GRAY38",
        srgb: [0.380392, 0.380392, 0.380392],
        linear: [0.119538, 0.119538, 0.119538],
    },
    StandardColour {
        name: "GRAY39",
        srgb: [0.388235, 0.388235, 0.388235],
        linear: [0.124772, 0.124772, 0.124772],
    },
    StandardColour {
        name: "GRAY40",
        srgb: [0.400000, 0.400000, 0.400000],
        linear: [0.132868, 0.132868, 0.132868],
    },
    StandardColour {
        name: "GRAY41",
        srgb: [0.411765, 0.411765, 0.411765],
        linear: [0.141264, 0.141264, 0.141264],
    },
    StandardColour {
        name: "GRAY42",
        srgb: [0.419608, 0.419608, 0.419608],
        linear: [0.147027, 0.147027, 0.147027],
    },
    StandardColour {
        name: "GRAY43",
        srgb: [0.431373, 0.431373, 0.431373],
        linear: [0.155927, 0.155927, 0.155927],
    },
    StandardColour {
        name: "GRAY44",
        srgb: [0.439216, 0.439216, 0.439216],
        linear: [0.162030, 0.162030, 0.162030],
    },
    StandardColour {
        name: "GRAY45",
        srgb: [0.450980, 0.450980, 0.450980],
        linear: [0.171441, 0.171441, 0.171441],
    },
    StandardColour {
        name: "GRAY46",
        srgb: [0.458824, 0.458824, 0.458824],
        linear: [0.177889, 0.177889, 0.177889],
    },
    StandardColour {
        name: "GRAY47",
        srgb: [0.470588, 0.470588, 0.470588],
        linear: [0.187821, 0.187821, 0.187821],
    },
    StandardColour {
        name: "GRAY48",
        srgb: [0.478431, 0.478431, 0.478431],
        linear: [0.194617, 0.194617, 0.194617],
    },
    StandardColour {
        name: "GRAY49",
        srgb: [0.490196, 0.490196, 0.490196],
        linear: [0.205079, 0.205079, 0.205079],
    },
    StandardColour {
        name: "GRAY50",
        srgb: [0.498039, 0.498039, 0.498039],
        linear: [0.212231, 0.212231, 0.212231],
    },
    StandardColour {
        name: "GRAY51",
        srgb: [0.509804, 0.509804, 0.509804],
        linear: [0.223228, 0.223228, 0.223228],
    },
    StandardColour {
        name: "GRAY52",
        srgb: [0.521569, 0.521569, 0.521569],
        linear: [0.234551, 0.234551, 0.234551],
    },
    StandardColour {
        name: "GRAY53",
        srgb: [0.529412, 0.529412, 0.529412],
        linear: [0.242281, 0.242281, 0.242281],
    },
    StandardColour {
        name: "GRAY54",
        srgb: [0.541176, 0.541176, 0.541176],
        linear: [0.254152, 0.254152, 0.254152],
    },
    StandardColour {
        name: "GRAY55",
        srgb: [0.549020, 0.549020, 0.549020],
        linear: [0.262251, 0.262251, 0.262251],
    },
    StandardColour {
        name: "GRAY56",
        srgb: [0.560784, 0.560784, 0.560784],
        linear: [0.274677, 0.274677, 0.274677],
    },
    StandardColour {
        name: "GRAY57",
        srgb: [0.568627, 0.568627, 0.568627],
        linear: [0.283148, 0.283148, 0.283148],
    },
    StandardColour {
        name: "GRAY58",
        srgb: [0.580392, 0.580392, 0.580392],
        linear: [0.296138, 0.296138, 0.296138],
    },
    StandardColour {
        name: "GRAY59",
        srgb: [0.588235, 0.588235, 0.588235],
        linear: [0.304987, 0.304987, 0.304987],
    },
    StandardColour {
        name: "GRAY60",
        srgb: [0.600000, 0.600000, 0.600000],
        linear: [0.318547, 0.318547, 0.318547],
    },
    StandardColour {
        name: "GRAY61",
        srgb: [0.611765, 0.611765, 0.611765],
        linear: [0.332452, 0.332452, 0.332452],
    },
    StandardColour {
        name: "GRAY62",
        srgb: [0.619608, 0.619608, 0.619608],
        linear: [0.341915, 0.341915, 0.341915],
    },
    StandardColour {
        name: "GRAY63",
        srgb: [0.631373, 0.631373, 0.631373],
        linear: [0.356401, 0.356401, 0.356401],
    },
    StandardColour {
        name: "GRAY64",
        srgb: [0.639216, 0.639216, 0.639216],
        linear: [0.366253, 0.366253, 0.366253],
    },
    StandardColour {
        name: "GRAY65",
        srgb: [0.650980, 0.650980, 0.650980],
        linear: [0.381326, 0.381326, 0.381326],
    },
    StandardColour {
        name: "GRAY66",
        srgb: [0.658824, 0.658824, 0.658824],
        linear: [0.391573, 0.391573, 0.391573],
    },
    StandardColour {
        name: "GRAY67",
        srgb: [0.670588, 0.670588, 0.670588],
        linear: [0.407240, 0.407240, 0.407240],
    },
    StandardColour {
        name: "GRAY68",
        srgb: [0.678431, 0.678431, 0.678431],
        linear: [0.417885, 0.417885, 0.417885],
    },
    StandardColour {
        name: "GRAY69",
        srgb: [0.690196, 0.690196, 0.690196],
        linear: [0.434154, 0.434154, 0.434154],
    },
    StandardColour {
        name: "GRAY70",
        srgb: [0.701961, 0.701961, 0.701961],
        linear: [0.450786, 0.450786, 0.450786],
    },
    StandardColour {
        name: "GRAY71",
        srgb: [0.709804, 0.709804, 0.709804],
        linear: [0.462077, 0.462077, 0.462077],
    },
    StandardColour {
        name: "GRAY72",
        srgb: [0.721569, 0.721569, 0.721569],
        linear: [0.479321, 0.479321, 0.479321],
    },
    StandardColour {
        name: "GRAY73",
        srgb: [0.729412, 0.729412, 0.729412],
        linear: [0.491021, 0.491021, 0.491021],
    },
    StandardColour {
        name: "GRAY74",
        srgb: [0.741176, 0.741176, 0.741176],
        linear: [0.508881, 0.508881, 0.508881],
    },
    StandardColour {
        name: "GRAY75",
        srgb: [0.749020, 0.749020, 0.749020],
        linear: [0.520996, 0.520996, 0.520996],
    },
    StandardColour {
        name: "GRAY76",
        srgb: [0.760784, 0.760784, 0.760784],
        linear: [0.539479, 0.539479, 0.539479],
    },
    StandardColour {
        name: "GRAY77",
        srgb: [0.768627, 0.768627, 0.768627],
        linear: [0.552011, 0.552011, 0.552011],
    },
    StandardColour {
        name: "GRAY78",
        srgb: [0.780392, 0.780392, 0.780392],
        linear: [0.571125, 0.571125, 0.571125],
    },
    StandardColour {
        name: "GRAY79",
        srgb: [0.788235, 0.788235, 0.788235],
        linear: [0.584078, 0.584078, 0.584078],
    },
    StandardColour {
        name: "GRAY80",
        srgb: [0.800000, 0.800000, 0.800000],
        linear: [0.603827, 0.603827, 0.603827],
    },
    StandardColour {
        name: "GRAY81",
        srgb: [0.811765, 0.811765, 0.811765],
        linear: [0.623961, 0.623961, 0.623961],
    },
    StandardColour {
        name: "GRAY82",
        srgb: [0.819608, 0.819608, 0.819608],
        linear: [0.637597, 0.637597, 0.637597],
    },
    StandardColour {
        name: "GRAY83",
        srgb: [0.831373, 0.831373, 0.831373],
        linear: [0.658376, 0.658376, 0.658376],
    },
    StandardColour {
        name: "GRAY85",
        srgb: [0.850980, 0.850980, 0.850980],
        linear: [0.693871, 0.693871, 0.693871],
    },
    StandardColour {
        name: "GRAY86",
        srgb: [0.858824, 0.858824, 0.858824],
        linear: [0.708377, 0.708377, 0.708377],
    },
    StandardColour {
        name: "GRAY87",
        srgb: [0.870588, 0.870588, 0.870588],
        linear: [0.730460, 0.730460, 0.730460],
    },
    StandardColour {
        name: "GRAY88",
        srgb: [0.878431, 0.878431, 0.878431],
        linear: [0.745404, 0.745404, 0.745404],
    },
    StandardColour {
        name: "GRAY89",
        srgb: [0.890196, 0.890196, 0.890196],
        linear: [0.768151, 0.768151, 0.768151],
    },
    StandardColour {
        name: "GRAY90",
        srgb: [0.898039, 0.898039, 0.898039],
        linear: [0.783537, 0.783537, 0.783537],
    },
    StandardColour {
        name: "GRAY91",
        srgb: [0.909804, 0.909804, 0.909804],
        linear: [0.806952, 0.806952, 0.806952],
    },
    StandardColour {
        name: "GRAY92",
        srgb: [0.921569, 0.921569, 0.921569],
        linear: [0.830771, 0.830771, 0.830771],
    },
    StandardColour {
        name: "GRAY93",
        srgb: [0.929412, 0.929412, 0.929412],
        linear: [0.846874, 0.846874, 0.846874],
    },
    StandardColour {
        name: "GRAY94",
        srgb: [0.941176, 0.941176, 0.941176],
        linear: [0.871366, 0.871366, 0.871366],
    },
    StandardColour {
        name: "GRAY95",
        srgb: [0.949020, 0.949020, 0.949020],
        linear: [0.887924, 0.887924, 0.887924],
    },
    StandardColour {
        name: "GRAY97",
        srgb: [0.968627, 0.968627, 0.968627],
        linear: [0.930110, 0.930110, 0.930110],
    },
    StandardColour {
        name: "GRAY98",
        srgb: [0.980392, 0.980392, 0.980392],
        linear: [0.955973, 0.955973, 0.955973],
    },
    StandardColour {
        name: "GRAY99",
        srgb: [0.988235, 0.988235, 0.988235],
        linear: [0.973445, 0.973445, 0.973445],
    },
    StandardColour {
        name: "GREEN",
        srgb: [0.000000, 1.000000, 0.000000],
        linear: [0.000000, 1.000000, 0.000000],
    },
    StandardColour {
        name: "GREEN2",
        srgb: [0.000000, 0.933333, 0.000000],
        linear: [0.000000, 0.854992, 0.000000],
    },
    StandardColour {
        name: "GREEN3",
        srgb: [0.000000, 0.803922, 0.000000],
        linear: [0.000000, 0.610496, 0.000000],
    },
    StandardColour {
        name: "GREEN4",
        srgb: [0.000000, 0.545098, 0.000000],
        linear: [0.000000, 0.258183, 0.000000],
    },
    StandardColour {
        name: "GREENYELLOW",
        srgb: [0.678431, 1.000000, 0.184314],
        linear: [0.417885, 1.000000, 0.028426],
    },
    StandardColour {
        name: "HONEYDEW",
        srgb: [0.941176, 1.000000, 0.941176],
        linear: [0.871366, 1.000000, 0.871366],
    },
    StandardColour {
        name: "HONEYDEW2",
        srgb: [0.878431, 0.933333, 0.878431],
        linear: [0.745404, 0.854992, 0.745404],
    },
    StandardColour {
        name: "HONEYDEW3",
        srgb: [0.756863, 0.803922, 0.756863],
        linear: [0.533277, 0.610496, 0.533277],
    },
    StandardColour {
        name: "HONEYDEW4",
        srgb: [0.513725, 0.545098, 0.513725],
        linear: [0.226965, 0.258183, 0.226965],
    },
    StandardColour {
        name: "HOTPINK",
        srgb: [1.000000, 0.411765, 0.705882],
        linear: [1.000000, 0.141264, 0.456411],
    },
    StandardColour {
        name: "HOTPINK1",
        srgb: [1.000000, 0.431373, 0.705882],
        linear: [1.000000, 0.155927, 0.456411],
    },
    StandardColour {
        name: "HOTPINK2",
        srgb: [0.933333, 0.415686, 0.654902],
        linear: [0.854992, 0.144128, 0.386430],
    },
    StandardColour {
        name: "HOTPINK3",
        srgb: [0.803922, 0.376471, 0.564706],
        linear: [0.610496, 0.116971, 0.278894],
    },
    StandardColour {
        name: "HOTPINK4",
        srgb: [0.545098, 0.227451, 0.384314],
        linear: [0.258183, 0.042311, 0.122139],
    },
    StandardColour {
        name: "INDIANRED",
        srgb: [0.803922, 0.360784, 0.360784],
        linear: [0.610496, 0.107023, 0.107023],
    },
    StandardColour {
        name: "INDIANRED1",
        srgb: [1.000000, 0.415686, 0.415686],
        linear: [1.000000, 0.144128, 0.144128],
    },
    StandardColour {
        name: "INDIANRED2",
        srgb: [0.933333, 0.388235, 0.388235],
        linear: [0.854992, 0.124772, 0.124772],
    },
    StandardColour {
        name: "INDIANRED3",
        srgb: [0.803922, 0.333333, 0.333333],
        linear: [0.610496, 0.090842, 0.090842],
    },
    StandardColour {
        name: "INDIANRED4",
        srgb: [0.545098, 0.227451, 0.227451],
        linear: [0.258183, 0.042311, 0.042311],
    },
    StandardColour {
        name: "IVORY",
        srgb: [1.000000, 1.000000, 0.941176],
        linear: [1.000000, 1.000000, 0.871366],
    },
    StandardColour {
        name: "IVORY2",
        srgb: [0.933333, 0.933333, 0.878431],
        linear: [0.854992, 0.854992, 0.745404],
    },
    StandardColour {
        name: "IVORY3",
        srgb: [0.803922, 0.803922, 0.756863],
        linear: [0.610496, 0.610496, 0.533277],
    },
    StandardColour {
        name: "IVORY4",
        srgb: [0.545098, 0.545098, 0.513725],
        linear: [0.258183, 0.258183, 0.226965],
    },
    StandardColour {
        name: "KHAKI",
        srgb: [0.941176, 0.901961, 0.549020],
        linear: [0.871366, 0.791299, 0.262251],
    },
    StandardColour {
        name: "KHAKI1",
        srgb: [1.000000, 0.964706, 0.560784],
        linear: [1.000000, 0.921582, 0.274677],
    },
    StandardColour {
        name: "KHAKI2",
        srgb: [0.933333, 0.901961, 0.521569],
        linear: [0.854992, 0.791299, 0.234551],
    },
    StandardColour {
        name: "KHAKI3",
        srgb: [0.803922, 0.776471, 0.450980],
        linear: [0.610496, 0.564712, 0.171441],
    },
    StandardColour {
        name: "KHAKI4",
        srgb: [0.545098, 0.525490, 0.305882],
        linear: [0.258183, 0.238397, 0.076185],
    },
    StandardColour {
        name: "LAVENDER",
        srgb: [0.901961, 0.901961, 0.980392],
        linear: [0.791299, 0.791299, 0.955973],
    },
    StandardColour {
        name: "LAVENDERBLUSH1",
        srgb: [1.000000, 0.941176, 0.960784],
        linear: [1.000000, 0.871366, 0.913098],
    },
    StandardColour {
        name: "LAVENDERBLUSH2",
        srgb: [0.933333, 0.878431, 0.898039],
        linear: [0.854992, 0.745404, 0.783537],
    },
    StandardColour {
        name: "LAVENDERBLUSH3",
        srgb: [0.803922, 0.756863, 0.772549],
        linear: [0.610496, 0.533277, 0.558340],
    },
    StandardColour {
        name: "LAVENDERBLUSH4",
        srgb: [0.545098, 0.513725, 0.525490],
        linear: [0.258183, 0.226965, 0.238397],
    },
    StandardColour {
        name: "LAWNGREEN",
        srgb: [0.486275, 0.988235, 0.000000],
        linear: [0.201557, 0.973445, 0.000000],
    },
    StandardColour {
        name: "LEMONCHIFFON1",
        srgb: [1.000000, 0.980392, 0.803922],
        linear: [1.000000, 0.955973, 0.610496],
    },
    StandardColour {
        name: "LEMONCHIFFON2",
        srgb: [0.933333, 0.913725, 0.749020],
        linear: [0.854992, 0.814846, 0.520996],
    },
    StandardColour {
        name: "LEMONCHIFFON3",
        srgb: [0.803922, 0.788235, 0.647059],
        linear: [0.610496, 0.584078, 0.376262],
    },
    StandardColour {
        name: "LEMONCHIFFON4",
        srgb: [0.545098, 0.537255, 0.439216],
        linear: [0.258183, 0.250158, 0.162030],
    },
    StandardColour {
        name: "LIGHTBLUE",
        srgb: [0.678431, 0.847059, 0.901961],
        linear: [0.417885, 0.686686, 0.791299],
    },
    StandardColour {
        name: "LIGHTBLUE1",
        srgb: [0.749020, 0.937255, 1.000000],
        linear: [0.520996, 0.863158, 1.000000],
    },
    StandardColour {
        name: "LIGHTBLUE2",
        srgb: [0.698039, 0.874510, 0.933333],
        linear: [0.445201, 0.737911, 0.854992],
    },
    StandardColour {
        name: "LIGHTBLUE3",
        srgb: [0.603922, 0.752941, 0.803922],
        linear: [0.323144, 0.527115, 0.610496],
    },
    StandardColour {
        name: "LIGHTBLUE4",
        srgb: [0.407843, 0.513725, 0.545098],
        linear: [0.138432, 0.226965, 0.258183],
    },
    StandardColour {
        name: "LIGHTCORAL",
        srgb: [0.941176, 0.501961, 0.501961],
        linear: [0.871366, 0.215861, 0.215861],
    },
    StandardColour {
        name: "LIGHTCYAN",
        srgb: [0.878431, 1.000000, 1.000000],
        linear: [0.745404, 1.000000, 1.000000],
    },
    StandardColour {
        name: "LIGHTCYAN2",
        srgb: [0.819608, 0.933333, 0.933333],
        linear: [0.637597, 0.854992, 0.854992],
    },
    StandardColour {
        name: "LIGHTCYAN3",
        srgb: [0.705882, 0.803922, 0.803922],
        linear: [0.456411, 0.610496, 0.610496],
    },
    StandardColour {
        name: "LIGHTCYAN4",
        srgb: [0.478431, 0.545098, 0.545098],
        linear: [0.194617, 0.258183, 0.258183],
    },
    StandardColour {
        name: "LIGHTGOLDENROD",
        srgb: [0.933333, 0.866667, 0.509804],
        linear: [0.854992, 0.723056, 0.223228],
    },
    StandardColour {
        name: "LIGHTGOLDENROD1",
        srgb: [1.000000, 0.925490, 0.545098],
        linear: [1.000000, 0.838799, 0.258183],
    },
    StandardColour {
        name: "LIGHTGOLDENROD2",
        srgb: [0.933333, 0.862745, 0.509804],
        linear: [0.854992, 0.715693, 0.223228],
    },
    StandardColour {
        name: "LIGHTGOLDENROD3",
        srgb: [0.803922, 0.745098, 0.439216],
        linear: [0.610496, 0.514918, 0.162030],
    },
    StandardColour {
        name: "LIGHTGOLDENROD4",
        srgb: [0.545098, 0.505882, 0.298039],
        linear: [0.258183, 0.219526, 0.072272],
    },
    StandardColour {
        name: "LIGHTGOLDENRODYELLOW",
        srgb: [0.980392, 0.980392, 0.823529],
        linear: [0.955973, 0.955973, 0.644479],
    },
    StandardColour {
        name: "LIGHTGRAY",
        srgb: [0.827451, 0.827451, 0.827451],
        linear: [0.651406, 0.651406, 0.651406],
    },
    StandardColour {
        name: "LIGHTPINK",
        srgb: [1.000000, 0.713725, 0.756863],
        linear: [1.000000, 0.467783, 0.533277],
    },
    StandardColour {
        name: "LIGHTPINK1",
        srgb: [1.000000, 0.682353, 0.725490],
        linear: [1.000000, 0.423268, 0.485150],
    },
    StandardColour {
        name: "LIGHTPINK2",
        srgb: [0.933333, 0.635294, 0.678431],
        linear: [0.854992, 0.361307, 0.417885],
    },
    StandardColour {
        name: "LIGHTPINK3",
        srgb: [0.803922, 0.549020, 0.584314],
        linear: [0.610496, 0.262251, 0.300544],
    },
    StandardColour {
        name: "LIGHTPINK4",
        srgb: [0.545098, 0.372549, 0.396078],
        linear: [0.258183, 0.114435, 0.130136],
    },
    StandardColour {
        name: "LIGHTSALMON1",
        srgb: [1.000000, 0.627451, 0.478431],
        linear: [1.000000, 0.351533, 0.194617],
    },
    StandardColour {
        name: "LIGHTSALMON2",
        srgb: [0.933333, 0.584314, 0.447059],
        linear: [0.854992, 0.300544, 0.168270],
    },
    StandardColour {
        name: "LIGHTSALMON3",
        srgb: [0.803922, 0.505882, 0.384314],
        linear: [0.610496, 0.219526, 0.122139],
    },
    StandardColour {
        name: "LIGHTSALMON4",
        srgb: [0.545098, 0.341176, 0.258824],
        linear: [0.258183, 0.095307, 0.054480],
    },
    StandardColour {
        name: "LIGHTSEAGREEN",
        srgb: [0.125490, 0.698039, 0.666667],
        linear: [0.014444, 0.445201, 0.401978],
    },
    StandardColour {
        name: "LIGHTSKYBLUE",
        srgb: [0.529412, 0.807843, 0.980392],
        linear: [0.242281, 0.617206, 0.955973],
    },
    StandardColour {
        name: "LIGHTSKYBLUE1",
        srgb: [0.690196, 0.886275, 1.000000],
        linear: [0.434154, 0.760525, 1.000000],
    },
    StandardColour {
        name: "LIGHTSKYBLUE2",
        srgb: [0.643137, 0.827451, 0.933333],
        linear: [0.371237, 0.651406, 0.854992],
    },
    StandardColour {
        name: "LIGHTSKYBLUE3",
        srgb: [0.552941, 0.713725, 0.803922],
        linear: [0.266355, 0.467783, 0.610496],
    },
    StandardColour {
        name: "LIGHTSKYBLUE4",
        srgb: [0.376471, 0.482353, 0.545098],
        linear: [0.116971, 0.198069, 0.258183],
    },
    StandardColour {
        name: "LIGHTSLATEBLUE",
        srgb: [0.517647, 0.439216, 1.000000],
        linear: [0.230740, 0.162030, 1.000000],
    },
    StandardColour {
        name: "LIGHTSLATEGRAY",
        srgb: [0.466667, 0.533333, 0.600000],
        linear: [0.184475, 0.246201, 0.318547],
    },
    StandardColour {
        name: "LIGHTSTEELBLUE",
        srgb: [0.690196, 0.768627, 0.870588],
        linear: [0.434154, 0.552011, 0.730460],
    },
    StandardColour {
        name: "LIGHTSTEELBLUE1",
        srgb: [0.792157, 0.882353, 1.000000],
        linear: [0.590619, 0.752942, 1.000000],
    },
    StandardColour {
        name: "LIGHTSTEELBLUE2",
        srgb: [0.737255, 0.823529, 0.933333],
        linear: [0.502887, 0.644479, 0.854992],
    },
    StandardColour {
        name: "LIGHTSTEELBLUE3",
        srgb: [0.635294, 0.709804, 0.803922],
        linear: [0.361307, 0.462077, 0.610496],
    },
    StandardColour {
        name: "LIGHTSTEELBLUE4",
        srgb: [0.431373, 0.482353, 0.545098],
        linear: [0.155927, 0.198069, 0.258183],
    },
    StandardColour {
        name: "LIGHTYELLOW",
        srgb: [1.000000, 1.000000, 0.878431],
        linear: [1.000000, 1.000000, 0.745404],
    },
    StandardColour {
        name: "LIGHTYELLOW2",
        srgb: [0.933333, 0.933333, 0.819608],
        linear: [0.854992, 0.854992, 0.637597],
    },
    StandardColour {
        name: "LIGHTYELLOW3",
        srgb: [0.803922, 0.803922, 0.705882],
        linear: [0.610496, 0.610496, 0.456411],
    },
    StandardColour {
        name: "LIGHTYELLOW4",
        srgb: [0.545098, 0.545098, 0.478431],
        linear: [0.258183, 0.258183, 0.194617],
    },
    StandardColour {
        name: "LIMEGREEN",
        srgb: [0.196078, 0.803922, 0.196078],
        linear: [0.031896, 0.610496, 0.031896],
    },
    StandardColour {
        name: "LINEN",
        srgb: [0.980392, 0.941176, 0.901961],
        linear: [0.955973, 0.871366, 0.791299],
    },
    StandardColour {
        name: "MAGENTA",
        srgb: [1.000000, 0.000000, 1.000000],
        linear: [1.000000, 0.000000, 1.000000],
    },
    StandardColour {
        name: "MAGENTA2",
        srgb: [0.933333, 0.000000, 0.933333],
        linear: [0.854992, 0.000000, 0.854992],
    },
    StandardColour {
        name: "MAGENTA3",
        srgb: [0.803922, 0.000000, 0.803922],
        linear: [0.610496, 0.000000, 0.610496],
    },
    StandardColour {
        name: "MAGENTA4",
        srgb: [0.545098, 0.000000, 0.545098],
        linear: [0.258183, 0.000000, 0.258183],
    },
    StandardColour {
        name: "MAROON",
        srgb: [0.690196, 0.188235, 0.376471],
        linear: [0.434154, 0.029557, 0.116971],
    },
    StandardColour {
        name: "MAROON1",
        srgb: [1.000000, 0.203922, 0.701961],
        linear: [1.000000, 0.034340, 0.450786],
    },
    StandardColour {
        name: "MAROON2",
        srgb: [0.933333, 0.188235, 0.654902],
        linear: [0.854992, 0.029557, 0.386430],
    },
    StandardColour {
        name: "MAROON3",
        srgb: [0.803922, 0.160784, 0.564706],
        linear: [0.610496, 0.022174, 0.278894],
    },
    StandardColour {
        name: "MAROON4",
        srgb: [0.545098, 0.109804, 0.384314],
        linear: [0.258183, 0.011612, 0.122139],
    },
    StandardColour {
        name: "MEDIUMAQUAMARINE",
        srgb: [0.400000, 0.803922, 0.666667],
        linear: [0.132868, 0.610496, 0.401978],
    },
    StandardColour {
        name: "MEDIUMORCHID",
        srgb: [0.729412, 0.333333, 0.827451],
        linear: [0.491021, 0.090842, 0.651406],
    },
    StandardColour {
        name: "MEDIUMORCHID1",
        srgb: [0.878431, 0.400000, 1.000000],
        linear: [0.745404, 0.132868, 1.000000],
    },
    StandardColour {
        name: "MEDIUMORCHID2",
        srgb: [0.819608, 0.372549, 0.933333],
        linear: [0.637597, 0.114435, 0.854992],
    },
    StandardColour {
        name: "MEDIUMORCHID3",
        srgb: [0.705882, 0.321569, 0.803922],
        linear: [0.456411, 0.084376, 0.610496],
    },
    StandardColour {
        name: "MEDIUMORCHID4",
        srgb: [0.478431, 0.215686, 0.545098],
        linear: [0.194617, 0.038204, 0.258183],
    },
    StandardColour {
        name: "MEDIUMPURPLE",
        srgb: [0.576471, 0.439216, 0.858824],
        linear: [0.291771, 0.162030, 0.708377],
    },
    StandardColour {
        name: "MEDIUMPURPLE1",
        srgb: [0.670588, 0.509804, 1.000000],
        linear: [0.407240, 0.223228, 1.000000],
    },
    StandardColour {
        name: "MEDIUMPURPLE2",
        srgb: [0.623529, 0.474510, 0.933333],
        linear: [0.346704, 0.191202, 0.854992],
    },
    StandardColour {
        name: "MEDIUMPURPLE3",
        srgb: [0.537255, 0.407843, 0.803922],
        linear: [0.250158, 0.138432, 0.610496],
    },
    StandardColour {
        name: "MEDIUMPURPLE4",
        srgb: [0.364706, 0.278431, 0.545098],
        linear: [0.109462, 0.063010, 0.258183],
    },
    StandardColour {
        name: "MEDIUMSEAGREEN",
        srgb: [0.235294, 0.701961, 0.443137],
        linear: [0.045186, 0.450786, 0.165132],
    },
    StandardColour {
        name: "MEDIUMSLATEBLUE",
        srgb: [0.482353, 0.407843, 0.933333],
        linear: [0.198069, 0.138432, 0.854992],
    },
    StandardColour {
        name: "MEDIUMSPRINGGREEN",
        srgb: [0.000000, 0.980392, 0.603922],
        linear: [0.000000, 0.955973, 0.323144],
    },
    StandardColour {
        name: "MEDIUMTURQUOISE",
        srgb: [0.282353, 0.819608, 0.800000],
        linear: [0.064803, 0.637597, 0.603827],
    },
    StandardColour {
        name: "MEDIUMVIOLETRED",
        srgb: [0.780392, 0.082353, 0.521569],
        linear: [0.571125, 0.007499, 0.234551],
    },
    StandardColour {
        name: "MIDNIGHTBLUE",
        srgb: [0.098039, 0.098039, 0.439216],
        linear: [0.009721, 0.009721, 0.162030],
    },
    StandardColour {
        name: "MINTCREAM",
        srgb: [0.960784, 1.000000, 0.980392],
        linear: [0.913098, 1.000000, 0.955973],
    },
    StandardColour {
        name: "MISTYROSE",
        srgb: [1.000000, 0.894118, 0.882353],
        linear: [1.000000, 0.775823, 0.752942],
    },
    StandardColour {
        name: "MISTYROSE2",
        srgb: [0.933333, 0.835294, 0.823529],
        linear: [0.854992, 0.665387, 0.644479],
    },
    StandardColour {
        name: "MISTYROSE3",
        srgb: [0.803922, 0.717647, 0.709804],
        linear: [0.610496, 0.473531, 0.462077],
    },
    StandardColour {
        name: "MISTYROSE4",
        srgb: [0.545098, 0.490196, 0.482353],
        linear: [0.258183, 0.205079, 0.198069],
    },
    StandardColour {
        name: "MOCCASIN",
        srgb: [1.000000, 0.894118, 0.709804],
        linear: [1.000000, 0.775823, 0.462077],
    },
    StandardColour {
        name: "NAVAJOWHITE1",
        srgb: [1.000000, 0.870588, 0.678431],
        linear: [1.000000, 0.730460, 0.417885],
    },
    StandardColour {
        name: "NAVAJOWHITE2",
        srgb: [0.933333, 0.811765, 0.631373],
        linear: [0.854992, 0.623961, 0.356401],
    },
    StandardColour {
        name: "NAVAJOWHITE3",
        srgb: [0.803922, 0.701961, 0.545098],
        linear: [0.610496, 0.450786, 0.258183],
    },
    StandardColour {
        name: "NAVAJOWHITE4",
        srgb: [0.545098, 0.474510, 0.368627],
        linear: [0.258183, 0.191202, 0.111932],
    },
    StandardColour {
        name: "NAVYBLUE",
        srgb: [0.000000, 0.000000, 0.501961],
        linear: [0.000000, 0.000000, 0.215861],
    },
    StandardColour {
        name: "OLDLACE",
        srgb: [0.992157, 0.960784, 0.901961],
        linear: [0.982251, 0.913098, 0.791299],
    },
    StandardColour {
        name: "OLIVEDRAB",
        srgb: [0.419608, 0.556863, 0.137255],
        linear: [0.147027, 0.270498, 0.016807],
    },
    StandardColour {
        name: "OLIVEDRAB1",
        srgb: [0.752941, 1.000000, 0.243137],
        linear: [0.527115, 1.000000, 0.048172],
    },
    StandardColour {
        name: "OLIVEDRAB2",
        srgb: [0.701961, 0.933333, 0.227451],
        linear: [0.450786, 0.854992, 0.042311],
    },
    StandardColour {
        name: "OLIVEDRAB3",
        srgb: [0.603922, 0.803922, 0.196078],
        linear: [0.323144, 0.610496, 0.031896],
    },
    StandardColour {
        name: "OLIVEDRAB4",
        srgb: [0.411765, 0.545098, 0.133333],
        linear: [0.141264, 0.258183, 0.015996],
    },
    StandardColour {
        name: "ORANGE",
        srgb: [1.000000, 0.647059, 0.000000],
        linear: [1.000000, 0.376262, 0.000000],
    },
    StandardColour {
        name: "ORANGE2",
        srgb: [0.933333, 0.603922, 0.000000],
        linear: [0.854992, 0.323144, 0.000000],
    },
    StandardColour {
        name: "ORANGE3",
        srgb: [0.803922, 0.521569, 0.000000],
        linear: [0.610496, 0.234551, 0.000000],
    },
    StandardColour {
        name: "ORANGE4",
        srgb: [0.545098, 0.352941, 0.000000],
        linear: [0.258183, 0.102242, 0.000000],
    },
    StandardColour {
        name: "ORANGERED",
        srgb: [1.000000, 0.270588, 0.000000],
        linear: [1.000000, 0.059511, 0.000000],
    },
    StandardColour {
        name: "ORANGERED2",
        srgb: [0.933333, 0.250980, 0.000000],
        linear: [0.854992, 0.051269, 0.000000],
    },
    StandardColour {
        name: "ORANGERED3",
        srgb: [0.803922, 0.215686, 0.000000],
        linear: [0.610496, 0.038204, 0.000000],
    },
    StandardColour {
        name: "ORANGERED4",
        srgb: [0.545098, 0.145098, 0.000000],
        linear: [0.258183, 0.018500, 0.000000],
    },
    StandardColour {
        name: "ORCHID",
        srgb: [0.854902, 0.439216, 0.839216],
        linear: [0.701102, 0.162030, 0.672444],
    },
    StandardColour {
        name: "ORCHID1",
        srgb: [1.000000, 0.513725, 0.980392],
        linear: [1.000000, 0.226965, 0.955973],
    },
    StandardColour {
        name: "ORCHID2",
        srgb: [0.933333, 0.478431, 0.913725],
        linear: [0.854992, 0.194617, 0.814846],
    },
    StandardColour {
        name: "ORCHID3",
        srgb: [0.803922, 0.411765, 0.788235],
        linear: [0.610496, 0.141264, 0.584078],
    },
    StandardColour {
        name: "ORCHID4",
        srgb: [0.545098, 0.278431, 0.537255],
        linear: [0.258183, 0.063010, 0.250158],
    },
    StandardColour {
        name: "PALEGOLDENROD",
        srgb: [0.933333, 0.909804, 0.666667],
        linear: [0.854992, 0.806952, 0.401978],
    },
    StandardColour {
        name: "PALEGREEN",
        srgb: [0.596078, 0.984314, 0.596078],
        linear: [0.313988, 0.964687, 0.313988],
    },
    StandardColour {
        name: "PALEGREEN1",
        srgb: [0.603922, 1.000000, 0.603922],
        linear: [0.323144, 1.000000, 0.323144],
    },
    StandardColour {
        name: "PALEGREEN2",
        srgb: [0.564706, 0.933333, 0.564706],
        linear: [0.278894, 0.854992, 0.278894],
    },
    StandardColour {
        name: "PALEGREEN3",
        srgb: [0.486275, 0.803922, 0.486275],
        linear: [0.201557, 0.610496, 0.201557],
    },
    StandardColour {
        name: "PALEGREEN4",
        srgb: [0.329412, 0.545098, 0.329412],
        linear: [0.088656, 0.258183, 0.088656],
    },
    StandardColour {
        name: "PALETURQUOISE",
        srgb: [0.686275, 0.933333, 0.933333],
        linear: [0.428691, 0.854992, 0.854992],
    },
    StandardColour {
        name: "PALETURQUOISE1",
        srgb: [0.733333, 1.000000, 1.000000],
        linear: [0.496933, 1.000000, 1.000000],
    },
    StandardColour {
        name: "PALETURQUOISE2",
        srgb: [0.682353, 0.933333, 0.933333],
        linear: [0.423268, 0.854992, 0.854992],
    },
    StandardColour {
        name: "PALETURQUOISE3",
        srgb: [0.588235, 0.803922, 0.803922],
        linear: [0.304987, 0.610496, 0.610496],
    },
    StandardColour {
        name: "PALETURQUOISE4",
        srgb: [0.400000, 0.545098, 0.545098],
        linear: [0.132868, 0.258183, 0.258183],
    },
    StandardColour {
        name: "PALEVIOLETRED",
        srgb: [0.858824, 0.439216, 0.576471],
        linear: [0.708377, 0.162030, 0.291771],
    },
    StandardColour {
        name: "PALEVIOLETRED1",
        srgb: [1.000000, 0.509804, 0.670588],
        linear: [1.000000, 0.223228, 0.407240],
    },
    StandardColour {
        name: "PALEVIOLETRED2",
        srgb: [0.933333, 0.474510, 0.623529],
        linear: [0.854992, 0.191202, 0.346704],
    },
    StandardColour {
        name: "PALEVIOLETRED3",
        srgb: [0.803922, 0.407843, 0.537255],
        linear: [0.610496, 0.138432, 0.250158],
    },
    StandardColour {
        name: "PALEVIOLETRED4",
        srgb: [0.545098, 0.278431, 0.364706],
        linear: [0.258183, 0.063010, 0.109462],
    },
    StandardColour {
        name: "PAPAYAWHIP",
        srgb: [1.000000, 0.937255, 0.835294],
        linear: [1.000000, 0.863158, 0.665387],
    },
    StandardColour {
        name: "PEACHPUFF",
        srgb: [1.000000, 0.854902, 0.725490],
        linear: [1.000000, 0.701102, 0.485150],
    },
    StandardColour {
        name: "PEACHPUFF2",
        srgb: [0.933333, 0.796078, 0.678431],
        linear: [0.854992, 0.597201, 0.417885],
    },
    StandardColour {
        name: "PEACHPUFF3",
        srgb: [0.803922, 0.686275, 0.584314],
        linear: [0.610496, 0.428691, 0.300544],
    },
    StandardColour {
        name: "PEACHPUFF4",
        srgb: [0.545098, 0.466667, 0.396078],
        linear: [0.258183, 0.184475, 0.130136],
    },
    StandardColour {
        name: "PERU",
        srgb: [0.803922, 0.521569, 0.247059],
        linear: [0.610496, 0.234551, 0.049707],
    },
    StandardColour {
        name: "PINK",
        srgb: [1.000000, 0.752941, 0.796078],
        linear: [1.000000, 0.527115, 0.597201],
    },
    StandardColour {
        name: "PINK1",
        srgb: [1.000000, 0.709804, 0.772549],
        linear: [1.000000, 0.462077, 0.558340],
    },
    StandardColour {
        name: "PINK2",
        srgb: [0.933333, 0.662745, 0.721569],
        linear: [0.854992, 0.396755, 0.479321],
    },
    StandardColour {
        name: "PINK3",
        srgb: [0.803922, 0.568627, 0.619608],
        linear: [0.610496, 0.283148, 0.341915],
    },
    StandardColour {
        name: "PINK4",
        srgb: [0.545098, 0.388235, 0.423529],
        linear: [0.258183, 0.124772, 0.149959],
    },
    StandardColour {
        name: "PLUM",
        srgb: [0.866667, 0.627451, 0.866667],
        linear: [0.723056, 0.351533, 0.723056],
    },
    StandardColour {
        name: "PLUM1",
        srgb: [1.000000, 0.733333, 1.000000],
        linear: [1.000000, 0.496933, 1.000000],
    },
    StandardColour {
        name: "PLUM2",
        srgb: [0.933333, 0.682353, 0.933333],
        linear: [0.854992, 0.423268, 0.854992],
    },
    StandardColour {
        name: "PLUM3",
        srgb: [0.803922, 0.588235, 0.803922],
        linear: [0.610496, 0.304987, 0.610496],
    },
    StandardColour {
        name: "PLUM4",
        srgb: [0.545098, 0.400000, 0.545098],
        linear: [0.258183, 0.132868, 0.258183],
    },
    StandardColour {
        name: "POWDERBLUE",
        srgb: [0.690196, 0.878431, 0.901961],
        linear: [0.434154, 0.745404, 0.791299],
    },
    StandardColour {
        name: "PURPLE",
        srgb: [0.627451, 0.125490, 0.941176],
        linear: [0.351533, 0.014444, 0.871366],
    },
    StandardColour {
        name: "PURPLE1",
        srgb: [0.607843, 0.188235, 1.000000],
        linear: [0.327778, 0.029557, 1.000000],
    },
    StandardColour {
        name: "PURPLE2",
        srgb: [0.568627, 0.172549, 0.933333],
        linear: [0.283148, 0.025187, 0.854992],
    },
    StandardColour {
        name: "PURPLE3",
        srgb: [0.490196, 0.149020, 0.803922],
        linear: [0.205079, 0.019382, 0.610496],
    },
    StandardColour {
        name: "PURPLE4",
        srgb: [0.333333, 0.101961, 0.545098],
        linear: [0.090842, 0.010330, 0.258183],
    },
    StandardColour {
        name: "RED",
        srgb: [1.000000, 0.000000, 0.000000],
        linear: [1.000000, 0.000000, 0.000000],
    },
    StandardColour {
        name: "RED2",
        srgb: [0.933333, 0.000000, 0.000000],
        linear: [0.854992, 0.000000, 0.000000],
    },
    StandardColour {
        name: "RED3",
        srgb: [0.803922, 0.000000, 0.000000],
        linear: [0.610496, 0.000000, 0.000000],
    },
    StandardColour {
        name: "RED4",
        srgb: [0.545098, 0.000000, 0.000000],
        linear: [0.258183, 0.000000, 0.000000],
    },
    StandardColour {
        name: "ROSYBROWN",
        srgb: [0.737255, 0.560784, 0.560784],
        linear: [0.502887, 0.274677, 0.274677],
    },
    StandardColour {
        name: "ROSYBROWN1",
        srgb: [1.000000, 0.756863, 0.756863],
        linear: [1.000000, 0.533277, 0.533277],
    },
    StandardColour {
        name: "ROSYBROWN2",
        srgb: [0.933333, 0.705882, 0.705882],
        linear: [0.854992, 0.456411, 0.456411],
    },
    StandardColour {
        name: "ROSYBROWN3",
        srgb: [0.803922, 0.607843, 0.607843],
        linear: [0.610496, 0.327778, 0.327778],
    },
    StandardColour {
        name: "ROSYBROWN4",
        srgb: [0.545098, 0.411765, 0.411765],
        linear: [0.258183, 0.141264, 0.141264],
    },
    StandardColour {
        name: "ROYALBLUE",
        srgb: [0.254902, 0.411765, 0.882353],
        linear: [0.052861, 0.141264, 0.752942],
    },
    StandardColour {
        name: "ROYALBLUE1",
        srgb: [0.282353, 0.462745, 1.000000],
        linear: [0.064803, 0.181164, 1.000000],
    },
    StandardColour {
        name: "ROYALBLUE2",
        srgb: [0.262745, 0.431373, 0.933333],
        linear: [0.056128, 0.155927, 0.854992],
    },
    StandardColour {
        name: "ROYALBLUE3",
        srgb: [0.227451, 0.372549, 0.803922],
        linear: [0.042311, 0.114435, 0.610496],
    },
    StandardColour {
        name: "ROYALBLUE4",
        srgb: [0.152941, 0.250980, 0.545098],
        linear: [0.020289, 0.051269, 0.258183],
    },
    StandardColour {
        name: "SADDLEBROWN",
        srgb: [0.545098, 0.270588, 0.074510],
        linear: [0.258183, 0.059511, 0.006512],
    },
    StandardColour {
        name: "SALMON",
        srgb: [0.980392, 0.501961, 0.447059],
        linear: [0.955973, 0.215861, 0.168270],
    },
    StandardColour {
        name: "SALMON1",
        srgb: [1.000000, 0.549020, 0.411765],
        linear: [1.000000, 0.262251, 0.141264],
    },
    StandardColour {
        name: "SALMON2",
        srgb: [0.933333, 0.509804, 0.384314],
        linear: [0.854992, 0.223228, 0.122139],
    },
    StandardColour {
        name: "SALMON3",
        srgb: [0.803922, 0.439216, 0.329412],
        linear: [0.610496, 0.162030, 0.088656],
    },
    StandardColour {
        name: "SALMON4",
        srgb: [0.545098, 0.298039, 0.223529],
        linear: [0.258183, 0.072272, 0.040915],
    },
    StandardColour {
        name: "SANDYBROWN",
        srgb: [0.956863, 0.643137, 0.376471],
        linear: [0.904662, 0.371237, 0.116971],
    },
    StandardColour {
        name: "SEAGREEN",
        srgb: [0.180392, 0.545098, 0.341176],
        linear: [0.027321, 0.258183, 0.095307],
    },
    StandardColour {
        name: "SEAGREEN1",
        srgb: [0.329412, 1.000000, 0.623529],
        linear: [0.088656, 1.000000, 0.346704],
    },
    StandardColour {
        name: "SEAGREEN2",
        srgb: [0.305882, 0.933333, 0.580392],
        linear: [0.076185, 0.854992, 0.296138],
    },
    StandardColour {
        name: "SEAGREEN3",
        srgb: [0.262745, 0.803922, 0.501961],
        linear: [0.056128, 0.610496, 0.215861],
    },
    StandardColour {
        name: "SEAGREEN4",
        srgb: [0.180392, 0.545098, 0.341176],
        linear: [0.027321, 0.258183, 0.095307],
    },
    StandardColour {
        name: "SEASHELL",
        srgb: [1.000000, 0.960784, 0.933333],
        linear: [1.000000, 0.913098, 0.854992],
    },
    StandardColour {
        name: "SEASHELL2",
        srgb: [0.933333, 0.898039, 0.870588],
        linear: [0.854992, 0.783537, 0.730460],
    },
    StandardColour {
        name: "SEASHELL3",
        srgb: [0.803922, 0.772549, 0.749020],
        linear: [0.610496, 0.558340, 0.520996],
    },
    StandardColour {
        name: "SEASHELL4",
        srgb: [0.545098, 0.525490, 0.509804],
        linear: [0.258183, 0.238397, 0.223228],
    },
    StandardColour {
        name: "BEET",
        srgb: [0.556863, 0.219608, 0.556863],
        linear: [0.270498, 0.039546, 0.270498],
    },
    StandardColour {
        name: "TEAL",
        srgb: [0.219608, 0.556863, 0.556863],
        linear: [0.039546, 0.270498, 0.270498],
    },
    StandardColour {
        name: "SIENNA",
        srgb: [0.627451, 0.321569, 0.176471],
        linear: [0.351533, 0.084376, 0.026241],
    },
    StandardColour {
        name: "SIENNA1",
        srgb: [1.000000, 0.509804, 0.278431],
        linear: [1.000000, 0.223228, 0.063010],
    },
    StandardColour {
        name: "SIENNA2",
        srgb: [0.933333, 0.474510, 0.258824],
        linear: [0.854992, 0.191202, 0.054480],
    },
    StandardColour {
        name: "SIENNA3",
        srgb: [0.803922, 0.407843, 0.223529],
        linear: [0.610496, 0.138432, 0.040915],
    },
    StandardColour {
        name: "SIENNA4",
        srgb: [0.545098, 0.278431, 0.149020],
        linear: [0.258183, 0.063010, 0.019382],
    },
    StandardColour {
        name: "SKYBLUE",
        srgb: [0.529412, 0.807843, 0.921569],
        linear: [0.242281, 0.617206, 0.830771],
    },
    StandardColour {
        name: "SKYBLUE1",
        srgb: [0.529412, 0.807843, 1.000000],
        linear: [0.242281, 0.617206, 1.000000],
    },
    StandardColour {
        name: "SKYBLUE2",
        srgb: [0.494118, 0.752941, 0.933333],
        linear: [0.208637, 0.527115, 0.854992],
    },
    StandardColour {
        name: "SKYBLUE3",
        srgb: [0.423529, 0.650980, 0.803922],
        linear: [0.149959, 0.381326, 0.610496],
    },
    StandardColour {
        name: "SKYBLUE4",
        srgb: [0.290196, 0.439216, 0.545098],
        linear: [0.068478, 0.162030, 0.258183],
    },
    StandardColour {
        name: "SLATEBLUE",
        srgb: [0.415686, 0.352941, 0.803922],
        linear: [0.144128, 0.102242, 0.610496],
    },
    StandardColour {
        name: "SLATEBLUE1",
        srgb: [0.513725, 0.435294, 1.000000],
        linear: [0.226965, 0.158961, 1.000000],
    },
    StandardColour {
        name: "SLATEBLUE2",
        srgb: [0.478431, 0.403922, 0.933333],
        linear: [0.194617, 0.135634, 0.854992],
    },
    StandardColour {
        name: "SLATEBLUE3",
        srgb: [0.411765, 0.349020, 0.803922],
        linear: [0.141264, 0.099899, 0.610496],
    },
    StandardColour {
        name: "SLATEBLUE4",
        srgb: [0.278431, 0.235294, 0.545098],
        linear: [0.063010, 0.045186, 0.258183],
    },
    StandardColour {
        name: "SLATEGRAY1",
        srgb: [0.776471, 0.886275, 1.000000],
        linear: [0.564712, 0.760525, 1.000000],
    },
    StandardColour {
        name: "SLATEGRAY2",
        srgb: [0.725490, 0.827451, 0.933333],
        linear: [0.485150, 0.651406, 0.854992],
    },
    StandardColour {
        name: "SLATEGRAY3",
        srgb: [0.623529, 0.713725, 0.803922],
        linear: [0.346704, 0.467783, 0.610496],
    },
    StandardColour {
        name: "SLATEGRAY4",
        srgb: [0.423529, 0.482353, 0.545098],
        linear: [0.149959, 0.198069, 0.258183],
    },
    StandardColour {
        name: "SLATEGRAY",
        srgb: [0.439216, 0.501961, 0.564706],
        linear: [0.162030, 0.215861, 0.278894],
    },
    StandardColour {
        name: "SNOW",
        srgb: [1.000000, 0.980392, 0.980392],
        linear: [1.000000, 0.955973, 0.955973],
    },
    StandardColour {
        name: "SNOW2",
        srgb: [0.933333, 0.913725, 0.913725],
        linear: [0.854992, 0.814846, 0.814846],
    },
    StandardColour {
        name: "SNOW3",
        srgb: [0.803922, 0.788235, 0.788235],
        linear: [0.610496, 0.584078, 0.584078],
    },
    StandardColour {
        name: "SNOW4",
        srgb: [0.545098, 0.537255, 0.537255],
        linear: [0.258183, 0.250158, 0.250158],
    },
    StandardColour {
        name: "SPRINGGREEN",
        srgb: [0.000000, 1.000000, 0.498039],
        linear: [0.000000, 1.000000, 0.212231],
    },
    StandardColour {
        name: "SPRINGGREEN2",
        srgb: [0.000000, 0.933333, 0.462745],
        linear: [0.000000, 0.854992, 0.181164],
    },
    StandardColour {
        name: "SPRINGGREEN3",
        srgb: [0.000000, 0.803922, 0.400000],
        linear: [0.000000, 0.610496, 0.132868],
    },
    StandardColour {
        name: "SPRINGGREEN4",
        srgb: [0.000000, 0.545098, 0.270588],
        linear: [0.000000, 0.258183, 0.059511],
    },
    StandardColour {
        name: "STEELBLUE",
        srgb: [0.274510, 0.509804, 0.705882],
        linear: [0.061246, 0.223228, 0.456411],
    },
    StandardColour {
        name: "STEELBLUE1",
        srgb: [0.388235, 0.721569, 1.000000],
        linear: [0.124772, 0.479321, 1.000000],
    },
    StandardColour {
        name: "STEELBLUE2",
        srgb: [0.360784, 0.674510, 0.933333],
        linear: [0.107023, 0.412543, 0.854992],
    },
    StandardColour {
        name: "STEELBLUE3",
        srgb: [0.309804, 0.580392, 0.803922],
        linear: [0.078187, 0.296138, 0.610496],
    },
    StandardColour {
        name: "STEELBLUE4",
        srgb: [0.211765, 0.392157, 0.545098],
        linear: [0.036890, 0.127438, 0.258183],
    },
    StandardColour {
        name: "TAN",
        srgb: [0.823529, 0.705882, 0.549020],
        linear: [0.644479, 0.456411, 0.262251],
    },
    StandardColour {
        name: "TAN1",
        srgb: [1.000000, 0.647059, 0.309804],
        linear: [1.000000, 0.376262, 0.078187],
    },
    StandardColour {
        name: "TAN2",
        srgb: [0.933333, 0.603922, 0.286275],
        linear: [0.854992, 0.323144, 0.066626],
    },
    StandardColour {
        name: "TAN3",
        srgb: [0.803922, 0.521569, 0.247059],
        linear: [0.610496, 0.234551, 0.049707],
    },
    StandardColour {
        name: "TAN4",
        srgb: [0.545098, 0.352941, 0.168627],
        linear: [0.258183, 0.102242, 0.024158],
    },
    StandardColour {
        name: "THISTLE",
        srgb: [0.847059, 0.749020, 0.847059],
        linear: [0.686686, 0.520996, 0.686686],
    },
    StandardColour {
        name: "THISTLE1",
        srgb: [1.000000, 0.882353, 1.000000],
        linear: [1.000000, 0.752942, 1.000000],
    },
    StandardColour {
        name: "THISTLE2",
        srgb: [0.933333, 0.823529, 0.933333],
        linear: [0.854992, 0.644479, 0.854992],
    },
    StandardColour {
        name: "THISTLE3",
        srgb: [0.803922, 0.709804, 0.803922],
        linear: [0.610496, 0.462077, 0.610496],
    },
    StandardColour {
        name: "THISTLE4",
        srgb: [0.545098, 0.482353, 0.545098],
        linear: [0.258183, 0.198069, 0.258183],
    },
    StandardColour {
        name: "TOMATO",
        srgb: [1.000000, 0.388235, 0.278431],
        linear: [1.000000, 0.124772, 0.063010],
    },
    StandardColour {
        name: "TOMATO2",
        srgb: [0.933333, 0.360784, 0.258824],
        linear: [0.854992, 0.107023, 0.054480],
    },
    StandardColour {
        name: "TOMATO3",
        srgb: [0.803922, 0.309804, 0.223529],
        linear: [0.610496, 0.078187, 0.040915],
    },
    StandardColour {
        name: "TOMATO4",
        srgb: [0.545098, 0.211765, 0.149020],
        linear: [0.258183, 0.036890, 0.019382],
    },
    StandardColour {
        name: "TURQUOISE",
        srgb: [0.250980, 0.878431, 0.815686],
        linear: [0.051269, 0.745404, 0.630757],
    },
    StandardColour {
        name: "TURQUOISE1",
        srgb: [0.000000, 0.960784, 1.000000],
        linear: [0.000000, 0.913098, 1.000000],
    },
    StandardColour {
        name: "TURQUOISE2",
        srgb: [0.000000, 0.898039, 0.933333],
        linear: [0.000000, 0.783537, 0.854992],
    },
    StandardColour {
        name: "TURQUOISE3",
        srgb: [0.000000, 0.772549, 0.803922],
        linear: [0.000000, 0.558340, 0.610496],
    },
    StandardColour {
        name: "TURQUOISE4",
        srgb: [0.000000, 0.525490, 0.545098],
        linear: [0.000000, 0.238397, 0.258183],
    },
    StandardColour {
        name: "VIOLET",
        srgb: [0.933333, 0.509804, 0.933333],
        linear: [0.854992, 0.223228, 0.854992],
    },
    StandardColour {
        name: "VIOLETRED",
        srgb: [0.815686, 0.125490, 0.564706],
        linear: [0.630757, 0.014444, 0.278894],
    },
    StandardColour {
        name: "VIOLETRED1",
        srgb: [1.000000, 0.243137, 0.588235],
        linear: [1.000000, 0.048172, 0.304987],
    },
    StandardColour {
        name: "VIOLETRED2",
        srgb: [0.933333, 0.227451, 0.549020],
        linear: [0.854992, 0.042311, 0.262251],
    },
    StandardColour {
        name: "VIOLETRED3",
        srgb: [0.803922, 0.196078, 0.470588],
        linear: [0.610496, 0.031896, 0.187821],
    },
    StandardColour {
        name: "VIOLETRED4",
        srgb: [0.545098, 0.133333, 0.321569],
        linear: [0.258183, 0.015996, 0.084376],
    },
    StandardColour {
        name: "WHEAT",
        srgb: [0.960784, 0.870588, 0.701961],
        linear: [0.913098, 0.730460, 0.450786],
    },
    StandardColour {
        name: "WHEAT1",
        srgb: [1.000000, 0.905882, 0.729412],
        linear: [1.000000, 0.799102, 0.491021],
    },
    StandardColour {
        name: "WHEAT2",
        srgb: [0.933333, 0.847059, 0.682353],
        linear: [0.854992, 0.686686, 0.423268],
    },
    StandardColour {
        name: "WHEAT3",
        srgb: [0.803922, 0.729412, 0.588235],
        linear: [0.610496, 0.491021, 0.304987],
    },
    StandardColour {
        name: "WHEAT4",
        srgb: [0.545098, 0.494118, 0.400000],
        linear: [0.258183, 0.208637, 0.132868],
    },
    StandardColour {
        name: "WHITESMOKE",
        srgb: [0.960784, 0.960784, 0.960784],
        linear: [0.913098, 0.913098, 0.913098],
    },
    StandardColour {
        name: "YELLOW",
        srgb: [1.000000, 1.000000, 0.000000],
        linear: [1.000000, 1.000000, 0.000000],
    },
    StandardColour {
        name: "YELLOW2",
        srgb: [0.933333, 0.933333, 0.000000],
        linear: [0.854992, 0.854992, 0.000000],
    },
    StandardColour {
        name: "YELLOW3",
        srgb: [0.803922, 0.803922, 0.000000],
        linear: [0.610496, 0.610496, 0.000000],
    },
    StandardColour {
        name: "YELLOW4",
        srgb: [0.545098, 0.545098, 0.000000],
        linear: [0.258183, 0.258183, 0.000000],
    },
    StandardColour {
        name: "YELLOWGREEN",
        srgb: [0.603922, 0.803922, 0.196078],
        linear: [0.323144, 0.610496, 0.031896],
    },
    StandardColour {
        name: "WHITE",
        srgb: [1.000000, 1.000000, 1.000000],
        linear: [1.000000, 1.000000, 1.000000],
    },
];

/// Converts one sRGB component to linear RGB (the reference double formula).
fn srgb_to_linear(v: f64) -> f64 {
    if v <= 0.04045 {
        v / 12.92
    } else {
        ((v + 0.055) / 1.055).powf(2.4)
    }
}

/// Converts one linear RGB component to sRGB (the reference double formula).
fn linear_to_srgb(v: f64) -> f64 {
    if v <= 0.0031308 {
        v * 12.92
    } else {
        v.powf(1.0 / 2.4) * 1.055 - 0.055
    }
}

/// Decodes a STEP colour RGB triple the way the reference reader does:
/// values above 1 are normalized by their maximum, components convert from
/// sRGB to linear and are stored as single precision.
pub(crate) fn decode_step_colour(rgb: [f64; 3]) -> [f32; 3] {
    let mut values = rgb;
    if values.iter().any(|v| *v > 1.0) {
        let max = values.iter().cloned().fold(0.0_f64, f64::max);
        if max > 0.0 {
            for v in &mut values {
                *v /= max;
            }
        }
    }
    [
        srgb_to_linear(values[0]) as f32,
        srgb_to_linear(values[1]) as f32,
        srgb_to_linear(values[2]) as f32,
    ]
}

/// Looks up a pre-defined colour name in the standard table.
pub(crate) fn pre_defined_linear(name: &str) -> Option<[f32; 3]> {
    let canonical = match name.to_ascii_lowercase().as_str() {
        "red" => "RED",
        "green" => "GREEN",
        "blue" => "BLUE",
        "yellow" => "YELLOW",
        "magenta" => "MAGENTA",
        "cyan" => "CYAN",
        "black" => "BLACK",
        "white" => "WHITE",
        _ => return None,
    };
    STANDARD_COLOURS
        .iter()
        .find(|colour| colour.name == canonical)
        .map(|colour| colour.linear)
}

/// Canonical key of a stored linear-RGB colour (the single-precision bits).
pub(crate) fn colour_key(linear: [f32; 3]) -> [u32; 3] {
    [
        linear[0].to_bits(),
        linear[1].to_bits(),
        linear[2].to_bits(),
    ]
}

/// Nearest standard colour name of a stored linear-RGB colour.
pub(crate) fn nearest_colour_name(linear: [f32; 3]) -> &'static str {
    let srgb = [
        linear_to_srgb(f64::from(linear[0])) as f32,
        linear_to_srgb(f64::from(linear[1])) as f32,
        linear_to_srgb(f64::from(linear[2])) as f32,
    ];
    let mut best = "BLACK";
    let mut best_distance = f32::INFINITY;
    for colour in STANDARD_COLOURS {
        let dr = srgb[0] - colour.srgb[0];
        let dg = srgb[1] - colour.srgb[1];
        let db = srgb[2] - colour.srgb[2];
        let distance = dr * dr + dg * dg + db * db;
        if distance < best_distance {
            best_distance = distance;
            best = colour.name;
        }
    }
    best
}
