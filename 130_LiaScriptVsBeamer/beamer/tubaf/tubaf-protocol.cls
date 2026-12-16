\NeedsTeXFormat{LaTeX2e}
\ProvidesClass{tubaf-protocol}[2024-04-18 TUBAF class for protocols (based on tubaf-article) by Marcus Herbig and Max Weiner]

\DeclareKeys[tubaf-protocol]{}

\DeclareUnknownKeyHandler[tubaf-protocol]{%
    \PassOptionsToClass{\CurrentOption}{tubaf-article}
}

\ProcessKeyOptions[tubaf-protocol]

\LoadClass[titlepage=true]{tubaf-article}

\RequirePackage{tabularray}
\RequirePackage{lastpage}
\RequirePackage{xstring}

\providecaptionname{english}{\tubaf@protocol@subject}{Protocol}
\providecaptionname{ngerman}{\tubaf@protocol@subject}{Protokoll}
\subject{\tubaf@protocol@subject}

\providecaptionname{english}{\tubaf@protocol@supervisorname}{\IfSubStr{\tubaf@protocol@supervisor}{\and}{Supervisors}{Supervisor}}
\providecaptionname{ngerman}{\tubaf@protocol@supervisorname}{Betreuer}

\providecaptionname{english}{\tubaf@protocol@coursename}{\IfSubStr{\tubaf@protocol@course}{\and}{Courses}{Course}}
\providecaptionname{ngerman}{\tubaf@protocol@coursename}{\IfSubStr{\tubaf@protocol@course}{\and}{Studiengänge}{Studiengang}}

\providecaptionname{english}{\tubaf@protocol@datename}{Date}
\providecaptionname{ngerman}{\tubaf@protocol@datename}{Datum}

\providecaptionname{english}{\tubaf@protocol@pagecountname}{Page Count}
\providecaptionname{ngerman}{\tubaf@protocol@pagecountname}{Seitenzahl}

\providecaptionname{english}{\tubaf@protocol@authorsname}{\IfSubStr{\tubaf@author}{\and}{Authors}{Author}}
\providecaptionname{ngerman}{\tubaf@protocol@authorsname}{\IfSubStr{\tubaf@author}{\and}{Autoren}{Autor}}

\providecaptionname{english}{\tubaf@protocol@matriculationnumbername}{\IfSubStr{\tubaf@protocol@matriculationnumber}{\and}{Matriculation-Numbers}{Matriculation-Number}}
\providecaptionname{ngerman}{\tubaf@protocol@matriculationnumbername}{\IfSubStr{\tubaf@protocol@matriculationnumber}{\and}{Matrikelnummern}{Matrikelnummer}}

\gdef\tubaf@protocol@supervisor{}
\newcommand{\supervisor}[1]{\gdef\tubaf@protocol@supervisor{#1}}

\gdef\tubaf@protocol@course{}
\newcommand{\course}[1]{\gdef\tubaf@protocol@course{#1}}

\gdef\tubaf@protocol@matriculationnumber{}
\newcommand{\matriculationnumber}[1]{\gdef\tubaf@protocol@matriculationnumber{#1}}

\newcommand{\module}[1]{\subtitle{#1}}
\newcommand{\experiment}[1]{\title{#1}}

\titlefoot{
    \let\and\\
    \edef\tubaf@protocol@foot@tablecontent{
        \ifx\tubaf@author\empty\else
        \noexpand\tubaf@protocol@authorsname:    & \tubaf@author     \\
        \fi
        \ifx\tubaf@protocol@matriculationnumber\empty\else
        \noexpand\tubaf@protocol@matriculationnumbername: & \tubaf@protocol@matriculationnumber \\
        \fi
        \ifx\tubaf@protocol@course\empty\else
        \noexpand\tubaf@protocol@coursename:     & \tubaf@protocol@course     \\
        \fi
        \ifx\tubaf@protocol@supervisor\empty\else
        \noexpand\tubaf@protocol@supervisorname: & \tubaf@protocol@supervisor \\
        \fi
        \ifx\tubaf@date\empty\else
        \tubaf@protocol@datename:       & \tubaf@date       \\
        \fi
        \tubaf@protocol@pagecountname:  & \pageref{LastPage}         \\
    }
    \begin{tblr}[expand=\tubaf@protocol@foot@tablecontent]{ll}
        \tubaf@protocol@foot@tablecontent
    \end{tblr}
}

\renewcommand{\tubaf@title@titlepage@prehook}{
    \let\@author\empty
    \let\@date\empty

    \renewcommand{\tubaf@title@titlepage@posthook}{
        \let\@author\tubaf@author
        \let\@date\tubaf@date
    }
}
