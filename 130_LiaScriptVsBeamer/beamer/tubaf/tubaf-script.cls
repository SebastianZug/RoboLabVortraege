\NeedsTeXFormat{LaTeX2e}
\ProvidesClass{tubaf-script}[2024-04-18 TUBAF class for lecture scripts (based on tubaf-report) by Marcus Herbig and Max Weiner]

\providecommand\tubaf@script@baseclass{tubaf-report}

\DeclareKeys[tubaf-script]{}

\DeclareUnknownKeyHandler[tubaf-script]{%
    \PassOptionsToClass{\CurrentOption}{\tubaf@script@baseclass}
}

\ProcessKeyOptions[tubaf-script]

\LoadClass{\tubaf@script@baseclass}

\SetKeys[tubaf-marks]{
    footmark=subject-title
}

\RequirePackage{tabularray}
\RequirePackage{lastpage}
\RequirePackage{scrbase}

\providecaptionname{english}{\tubaf@script@pagecountname}{Page Count}
\providecaptionname{ngerman}{\tubaf@script@pagecountname}{Seitenzahl}

\providecaptionname{english}{\tubaf@script@subject}{Lecture Script}
\providecaptionname{ngerman}{\tubaf@script@subject}{Vorlesungsskript}

\subject{\tubaf@script@subject}

\gdef\tubaf@script@course{}
\gdef\tubaf@script@course@short{}
\newcommand{\course}[2][]{
    \gdef\tubaf@script@course{#2}
    \IfArgIsEmpty{#1}{\gdef\tubaf@script@course@short{#2}}{\gdef\tubaf@script@course@short{#1}}
}
\subtitle{\tubaf@script@course}

\gdef\tubaf@script@module{}
\gdef\tubaf@script@module@short{}
\newcommand{\module}[2][]{
    \gdef\tubaf@script@module{#2}
    \IfArgIsEmpty{#1}{\gdef\tubaf@script@module@short{#2}}{\gdef\tubaf@script@module@short{#1}}
}
\title[\tubaf@script@module@short]{\tubaf@script@module}

\gdef\tubaf@script@semester{}
\gdef\tubaf@script@semester@short{}
\newcommand{\semester}[2][]{
    \gdef\tubaf@script@semester{#2}
    \IfArgIsEmpty{#1}{\gdef\tubaf@script@semester@short{#2}}{\gdef\tubaf@script@semester@short{#1}}
}
\date{\tubaf@script@semester}
