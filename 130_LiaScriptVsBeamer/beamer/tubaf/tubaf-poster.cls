\NeedsTeXFormat{LaTeX2e}
\ProvidesClass{tubaf-poster}[2026-01-14 TUBAF Poster Class (based on beamerposter) by Sophie Hildebrand]

\LoadClass[onlytextwidth,                             % onlytextwidth for columns to be within the margins: https://tex.stackexchange.com/questions/656149/why-is-the-columns-environment-wider-than-the-text-width
    color-primary = tubaf-primary-dark,         % blocks
    color-secondary = tubaf-primary-dark,       % alerted blocks
    color-tertiary = tubaf-accent-yellow3,      % example blocks
]{tubaf-beamer}
\setbeamertemplate{blocks}[simple]

\DeclareKeys[tubaf-poster]{%
    dark-foot-trapezoid.if = @tubaf@poster@foot@darktrapezoid,
    dark-foot-trapezoid.usage = preamble,
}

\SetKeys[tubaf-poster]{dark-foot-trapezoid = false}

\DeclareUnknownKeyHandler[tubaf-poster]{%
    \PassOptionsToClass{\CurrentOption}{tubaf-beamer}
}

\ProcessKeyOptions[tubaf-poster]
\RequirePackage[size=a0,orientation=portrait, scale=1.73]{beamerposter}

\RequirePackage{tikz}
\RequirePackage{tubaf-color}
\RequirePackage{tubaf-logo}
\RequirePackage[sans]{tubaf-fonts}
\RequirePackage{tubaf-trapezoid}

% Colors
\definecolor{tubafgray}{RGB}{64,64,64}

% New Footline Commands
\newcommand\insertfaculty{}\newcommand\faculty[1]{\gdef\insertfaculty{#1}}
\newcommand\insertstreet{}\newcommand\street[1]{\gdef\insertstreet{#1}}
\newcommand\insertphone{}\newcommand\phone[1]{\gdef\insertphone{#1}}
\newcommand\insertmail{}\newcommand\mail[1]{\gdef\insertmail{#1}}
\newcommand\insertweb{}\newcommand\web[1]{\gdef\insertweb{#1}}

\newcommand{\insertpartnerlogo}{}
\setbeamertemplate{partner logos}{\insertpartnerlogo}

\RequirePackage{pgffor}

\newcommand{\partnerlogo}[1]{%
    \gdef\insertpartnerlogo{%
        \def\tubaf@firstlogo{1}%
        \foreach \logo in {#1} {%
            \ifx\tubaf@firstlogo\empty\else
            \hspace{20mm}%
            \fi
            \resizebox{!}{50mm}{\logo}%
            \let\tubaf@firstlogo\empty
        }%
    }%
}

% Font Sizes + Colors
\setbeamerfont{title}{size=\fontsize{80}{90}\selectfont,series=\bfseries}
\setbeamerfont{subtitle}{size=\fontsize{54}{74}\selectfont}
\setbeamercolor{subtitle}{fg=tubafgray}
\setbeamerfont{author}{size=\fontsize{40}{60}\selectfont}
\setbeamercolor{author}{fg=tubafgray}

\setbeamerfont{faculty-light}{size=\fontsize{36}{72}\selectfont}
\setbeamerfont{street-light}{size=\fontsize{24}{48}\selectfont}

\setbeamerfont{faculty-dark}{size=\fontsize{28}{56}\selectfont}

\setbeamerfont{block title}{size=\fontsize{44}{48}\selectfont,series=\bfseries}
\setbeamercolor{block title}{fg=black}
\setbeamercolor{block title alerted}{fg=white}
\setbeamercolor{block title example}{fg=black}

\setbeamerfont{block text}{size=\fontsize{32}{40}\selectfont}
\setbeamercolor{block body alerted}{bg=palette secondary.fg, use=palette secondary, fg = white}
\setbeamercolor{block body example}{bg=palette tertiary.fg, use=palette tertiary, fg = black}

\setbeamersize{text margin left=40mm, text margin right=40mm}
\setlength{\logoheadsize}{7cm}

% Logo Head and Title / Subtitle / Author in Headline
\setbeamertemplate{headline}{
    \vspace{\Gm@lmargin}%
    \hspace{\Gm@lmargin}%
    \begin{minipage}[t]{\dimeval{\paperwidth - \Gm@lmargin - \Gm@rmargin}}
        \usebeamertemplate{title logo primary}%
        \hfill%
        \usebeamertemplate{title logo secondary}\par%
        \vspace{\Gm@lmargin}
        \raggedright%
        {\usebeamerfont{title}\usebeamercolor[fg]{title}\inserttitle\par}%
        \vspace{2mm}%
        {\usebeamerfont{subtitle}\usebeamercolor[fg]{subtitle}\insertsubtitle\par}%
        \vspace{4mm}%
        {\usebeamerfont{author}\usebeamercolor[fg]{author}\insertauthor\par}%
    \end{minipage}
    \vspace{1em}%
}

% Trapezoid in Background
\setbeamertemplate{background}{
    \begin{tikzpicture}[remember picture, overlay]
        \if@tubaf@poster@foot@darktrapezoid
        % dark trapezoid
        \tubaftrapezoidbottom[fill=tubaf-primary-dark,opacity=1]{\dimexpr\footsize+50mm\relax};
        \else
        % light trapezoid
        \tubaftrapezoidbottom[fill=tubaf-accent-blue1,opacity=0.25]{\dimexpr\footsize+200mm\relax};
        \fi
    \end{tikzpicture}
}

% Footline Content (Faculty, Institute and Partner xxLogos)
\setbeamertemplate{footline}{
    \begin{tikzpicture}[remember picture, overlay]
        \if@tubaf@poster@foot@darktrapezoid
        \node[anchor=south west,align=flush left,text=white] (footline-text-dark) at ($(current page.south west)+(40mm,20mm)$) {%
            {\usebeamerfont{faculty-dark}\insertfaculty\ | \insertinstitute} \\[5mm]
            {\usebeamerfont{faculty-dark}\insertstreet\ | 09599 Freiberg\ | \insertphone\ | \insertmail\ | \insertweb}%
        };
        \node[anchor=south west] (footline-logo-dark) at ($(footline-text-dark.north west)+(0mm,40mm)$) {\usebeamertemplate{partner logos}};
        \else
        \node[anchor=south west,align=flush left,text=tubaf-primary-dark] (footline-text) at ($(current page.south west)+(40mm,20mm)$) {%
            {\usebeamerfont{faculty-light}\insertfaculty\ | \insertinstitute} \\[10mm]
            {\usebeamerfont{street-light}\insertstreet\ | 09599 Freiberg\ | \insertphone\ | \insertmail\ | \insertweb}%
        };
        \node[anchor=south east] (footline-logo) at ($(current page.south east)+(-40mm,20mm)$) {\usebeamertemplate{partner logos}};
        \fi
    \end{tikzpicture}
}

\newlength{\tubaf@poster@block@padding}
\newlength{\tubaf@poster@block@margin}

\AtBeginDocument{
    \setlength{\tubaf@poster@block@padding}{0.75ex}
    \setlength{\tubaf@poster@block@margin}{\dimeval{\medskipamount + \baselineskip}}
    \setlength{\smallskipamount}{3mm}
    \setlength{\medskipamount}{6mm}
    \setlength{\bigskipamount}{12mm}
}

\NewExpandableDocumentCommand\col{O{1} m}{
    \dimeval{
        (\linewidth - (\tubaf@poster@block@padding * 2 + \smallskipamount + \medskipamount) * \inteval{#2 - 1}) / #2 * #1
        + (\tubaf@poster@block@padding * 2 + \smallskipamount + \medskipamount) * \inteval{#1 - 1}
    }
}

\AfterEndEnvironment{columns}{\smallskip}
