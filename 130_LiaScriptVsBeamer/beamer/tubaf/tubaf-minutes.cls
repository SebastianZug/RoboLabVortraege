\NeedsTeXFormat{LaTeX2e}
\ProvidesClass{tubaf-minutes}[2024-04-18 TUBAF class for minutes of meetings (based on tubaf-article)]

\DeclareKeys[tubaf-minutes]{
    quorum.store=\tubaf@minutes@quorum,
    quorum.usage=preamble,
}

\DeclareUnknownKeyHandler[tubaf-minutes]{%
    \PassOptionsToClass{\CurrentOption}{tubaf-article}
}

\SetKeys[tubaf-minutes]{
    quorum=none,
}

\ProcessKeyOptions[tubaf-minutes]

\LoadClass{tubaf-article}

\providecaptionname{english}{\tubaf@minutes@subject}{Meeting Minutes}
\providecaptionname{ngerman}{\tubaf@minutes@subject}{Sitzungsprotokoll}

\RequirePackage{tubaf-marks}
\SetKeys[tubaf-marks]{
    footmark=subject-title
}

\subject{\tubaf@minutes@subject}

\RequirePackage{lastpage}
\RequirePackage{xstring}
\RequirePackage{siunitx}
\RequirePackage{noindentafter}
\RequirePackage{tabularray}
\UseTblrLibrary{booktabs}

\providecaptionname{english}{\tubaf@minutes@attendance@heading}{List of Attendance}
\providecaptionname{ngerman}{\tubaf@minutes@attendance@heading}{Anwesenheitsliste}

\providecaptionname{english}{\tubaf@minutes@guests@heading}{List of Guests}
\providecaptionname{ngerman}{\tubaf@minutes@guests@heading}{Gästeliste}

\providecaptionname{english}{\tubaf@minutes@attendance@name}{Name}
\providecaptionname{ngerman}{\tubaf@minutes@attendance@name}{Name}

\providecaptionname{english}{\tubaf@minutes@attendance@present}{Present?}
\providecaptionname{ngerman}{\tubaf@minutes@attendance@present}{Anwesend?}

\providecaptionname{english}{\tubaf@minutes@attendance@yes}{yes}
\providecaptionname{ngerman}{\tubaf@minutes@attendance@yes}{ja}

\providecaptionname{english}{\tubaf@minutes@attendance@no}{no}
\providecaptionname{ngerman}{\tubaf@minutes@attendance@no}{nein}

\providecaptionname{english}{\excused}{excused}
\providecaptionname{ngerman}{\excused}{entschuldigt}

\providecaptionname{english}{\unexcused}{unexcused}
\providecaptionname{ngerman}{\unexcused}{unentschuldigt}

\providecaptionname{english}{\tubaf@minutes@attendance@quorum}{The quorum of \qty[mode=text]{\tubaf@minutes@quorum}{\percent} has \if@tubaf@minutes@quorum@reached\else\emph{not} \fi been reached with an attendance of \qty[mode=text, round-mode=places]{\tubaf@minutes@quorum@attendance}{\percent}.}
\providecaptionname{ngerman}{\tubaf@minutes@attendance@quorum}{Das Quorum von \qty[mode=text]{\tubaf@minutes@quorum}{\percent} wurde \if@tubaf@minutes@quorum@reached\else\emph{nicht} \fi erreicht mit einer Anwesenheit von \qty[mode=text, round-mode=places]{\tubaf@minutes@quorum@attendance}{\percent}.}

\newif\if@tubaf@minutes@inattendanceenv
\newif\if@tubaf@minutes@inguestsenv
\newif\if@tubaf@minutes@quorum@reached
\newcounter{tubaf@minutes@attendance@present}
\newcounter{tubaf@minutes@attendance@total}

\NewDocumentCommand\attendee{m o s o}{%
    \if@tubaf@minutes@inattendanceenv\else\ClassError{tubaf-minutes}{Command '\protect\attendee' can only be used within the 'attendance' environment}{}\fi%
    \stepcounter{tubaf@minutes@attendance@total}
    \IfBooleanTF{#3}{}{\stepcounter{tubaf@minutes@attendance@present}}
    \edef\tubaf@minutes@attendance@content{%
        \tubaf@minutes@attendance@content
        #1\IfNoValueF{#2}{\ (#2)} & \IfBooleanTF{#3}{\tubaf@minutes@attendance@no}{\tubaf@minutes@attendance@yes}\IfNoValueF{#4}{, #4} \\
    }
}

\NewDocumentCommand\guest{m o s o}{%
    \if@tubaf@minutes@inguestsenv\else\ClassError{tubaf-minutes}{Command '\protect\guest' can only be used within the 'guests' environment}{}\fi%
    \edef\tubaf@minutes@guests@content{%
        \tubaf@minutes@guests@content
        #1\IfNoValueF{#2}{\ (#2)} & \IfBooleanTF{#3}{\tubaf@minutes@attendance@no}{\tubaf@minutes@attendance@yes}\IfNoValueF{#4}{, #4} \\
    }
}

\newcommand\tubaf@minutes@makequorum{
    \Ifstr{\tubaf@minutes@quorum}{none}{}{
        \edef\tubaf@minutes@quorum@attendance{\fpeval{\value{tubaf@minutes@attendance@present} / \value{tubaf@minutes@attendance@total} * 100}}
        \if\fpeval{\tubaf@minutes@quorum@attendance >= \tubaf@minutes@quorum}1
        \@tubaf@minutes@quorum@reachedtrue
        \else
        \@tubaf@minutes@quorum@reachedfalse
        \fi
    }
}

\NewDocumentEnvironment{attendance}{s O{\tubaf@minutes@attendance@heading}}{%
    \IfBooleanTF{#1}{
    \section*{#2}}{
    \section{#2}}
    \@tubaf@minutes@inattendanceenvtrue
    \setcounter{tubaf@minutes@attendance@present}{0}
    \setcounter{tubaf@minutes@attendance@total}{0}
    \def\tubaf@minutes@attendance@content{}
}{
    \begin{longtblr}[
            label=none,
            entry=none,
            expand=\tubaf@minutes@attendance@content,
        ]{
            colspec={X[l]l},
            rowhead=1,
        }
        \toprule
        \tubaf@minutes@attendance@name & \tubaf@minutes@attendance@present \\
        \midrule
        \tubaf@minutes@attendance@content
        \bottomrule
    \end{longtblr}\par
    \tubaf@minutes@makequorum
    \Ifstr{\tubaf@minutes@quorum}{none}{}{\noindent\tubaf@minutes@attendance@quorum}
    \@tubaf@minutes@inattendanceenvfalse\par
}

\NewDocumentEnvironment{guests}{s O{\tubaf@minutes@guests@heading}}{%
    \IfBooleanTF{#1}{
    \section*{#2}}{
    \section{#2}}
    \@tubaf@minutes@inguestsenvtrue
    \def\tubaf@minutes@guests@content{}
}{
    \begin{longtblr}[
            label=none,
            entry=none,
            expand=\tubaf@minutes@guests@content,
        ]{
            colspec={X[l]l},
            rowhead=1,
        }
        \toprule
        \tubaf@minutes@attendance@name & \tubaf@minutes@attendance@present \\
        \midrule
        \tubaf@minutes@guests@content
        \bottomrule
    \end{longtblr}\par
    \@tubaf@minutes@inguestsenvfalse\par
}

\providecaptionname{english}{\tubaf@minutes@leaveswithouttime}{\tubaf@minutes@leaves@name\ leaves the meeting.}
\providecaptionname{ngerman}{\tubaf@minutes@leaveswithouttime}{\tubaf@minutes@leaves@name\ verlässt die Sitzung.}
\providecaptionname{english}{\tubaf@minutes@leaveswithtime}{\tubaf@minutes@leaves@name\ leaves the meeting at \tubaf@minutes@leaves@time.}
\providecaptionname{ngerman}{\tubaf@minutes@leaveswithtime}{\tubaf@minutes@leaves@name\ verlässt die Sitzung um \tubaf@minutes@leaves@time.}

\providecaptionname{english}{\tubaf@minutes@leaves@quorum}{The quorum of \qty[mode=text]{\tubaf@minutes@quorum}{\percent} \if@tubaf@minutes@quorum@reached still \else \emph{no more} \fi reached with an attendance of \qty[mode=text, round-mode=places]{\tubaf@minutes@quorum@attendance}{\percent}.}
\providecaptionname{ngerman}{\tubaf@minutes@leaves@quorum}{Das Quorum von \qty[mode=text]{\tubaf@minutes@quorum}{\percent} wird \if@tubaf@minutes@quorum@reached weiterhin \else \emph{nicht mehr} \fi erreicht mit einer Anwesenheit von \qty[mode=text, round-mode=places]{\tubaf@minutes@quorum@attendance}{\percent}.}

\NewDocumentCommand\attendeeleaves{m o}{
    \def\tubaf@minutes@leaves@name{#1}
    \addtocounter{tubaf@minutes@attendance@present}{-1}
    \tubaf@minutes@makequorum
    \IfNoValueTF{#2}{\tubaf@minutes@leaveswithouttime}{\def\tubaf@minutes@leaves@time{#2}\tubaf@minutes@leaveswithtime}
    \Ifstr{\tubaf@minutes@quorum}{none}{}{\ \tubaf@minutes@leaves@quorum}
}

\NewDocumentCommand\guestleaves{m o}{
    \def\tubaf@minutes@leaves@name{#1}
    \IfNoValueTF{#2}{\tubaf@minutes@leaveswithouttime}{\def\tubaf@minutes@leaves@time{#2}\tubaf@minutes@leaveswithtime}
}

\gdef\tubaf@minutes@location{}
\newcommand{\location}[1]{\gdef\tubaf@minutes@location{#1}}

\gdef\tubaf@minutes@chair{}
\newcommand{\chair}[1]{\gdef\tubaf@minutes@chair{#1}}

\gdef\tubaf@minutes@timestart{}
\gdef\tubaf@minutes@timeend{}
\RenewDocumentCommand\date{m o o}{
    \gdef\@date{#1}
    \IfNoValueF{#2}{\gdef\tubaf@minutes@timestart{#2}}
    \IfNoValueF{#3}{\gdef\tubaf@minutes@timeend{#3}}
}

\providecaptionname{english}{\tubaf@minutes@datename}{Date}
\providecaptionname{ngerman}{\tubaf@minutes@datename}{Datum}

\providecaptionname{english}{\tubaf@minutes@locationname}{Location}
\providecaptionname{ngerman}{\tubaf@minutes@locationname}{Ort}

\providecaptionname{english}{\tubaf@minutes@pagecountname}{Page Count}
\providecaptionname{ngerman}{\tubaf@minutes@pagecountname}{Seitenzahl}

\providecaptionname{english}{\tubaf@minutes@authorname}{\IfSubStr{\tubaf@minutes@author}{\and}{Recorders}{Recorder}}
\providecaptionname{ngerman}{\tubaf@minutes@authorname}{Protokollführer}

\providecaptionname{english}{\tubaf@minutes@chairname}{\IfSubStr{\tubaf@minutes@chair}{\and}{Chairs}{Chair}}
\providecaptionname{ngerman}{\tubaf@minutes@chairname}{Vorsitz}

\titlefoot{
    \renewcommand{\and}{\\}
    \edef\tubaf@minutes@foot@tablecontent{%
        \ifx\tubaf@minutes@date\empty\else
        \noexpand\tubaf@minutes@datename:       & {\tubaf@minutes@date\ifx\tubaf@minutes@timestart\empty\else,\ \tubaf@minutes@timestart \ifx\tubaf@minutes@timeend\empty\else\ --\ \tubaf@minutes@timeend\fi\fi}      \\
        \fi
        \ifx\tubaf@minutes@location\empty\else
        \noexpand\tubaf@minutes@locationname:       & {\tubaf@minutes@location}       \\
        \fi
        \ifx\tubaf@minutes@chair\empty\else
        \noexpand\tubaf@minutes@chairname:    & {\tubaf@minutes@chair}     \\
        \fi
        \ifx\tubaf@minutes@author\empty\else
        \noexpand\tubaf@minutes@authorname:    & {\tubaf@minutes@author}     \\
        \fi
        \tubaf@minutes@pagecountname:  & \pageref{LastPage}         \\
    }%
    \begin{tblr}[expand=\tubaf@minutes@foot@tablecontent]{colspec={ll},leftsep=0pt, rowsep=0pt}
        \tubaf@minutes@foot@tablecontent
    \end{tblr}
}

\renewcommand{\tubaf@title@title@prehook}{
    \let\tubaf@minutes@author\@author
    \let\tubaf@minutes@date\@date
    \let\@author\empty
    \let\@date\empty

    \renewcommand{\tubaf@title@title@posthook}{
        \let\@author\tubaf@minutes@author
        \let\@date\tubaf@minutes@date
    }
}

\renewcommand{\tubaf@title@titlepage@prehook}{
    \let\tubaf@minutes@author\@author
    \let\tubaf@minutes@date\@date
    \let\@author\empty
    \let\@date\empty

    \renewcommand{\tubaf@title@titlepage@posthook}{
        \let\@author\tubaf@minutes@author
        \let\@date\tubaf@minutes@date
    }
}

\providecaptionname{english}{\tubaf@minutes@voting@name}{Voting}
\providecaptionname{ngerman}{\tubaf@minutes@voting@name}{Abstimmung}

\providecaptionname{english}{\tubaf@minutes@voting@namepl}{Votings}
\providecaptionname{ngerman}{\tubaf@minutes@voting@namepl}{Abstimmungen}

\providecaptionname{english}{\tubaf@minutes@voting@option@name}{Option}
\providecaptionname{ngerman}{\tubaf@minutes@voting@option@name}{Option}

\providecaptionname{english}{\tubaf@minutes@voting@votes@name}{Votes}
\providecaptionname{ngerman}{\tubaf@minutes@voting@votes@name}{Stimmen}

\providecaptionname{english}{\tubaf@minutes@voting@share@name}{Share}
\providecaptionname{ngerman}{\tubaf@minutes@voting@share@name}{Anteil}

\providecaptionname{english}{\tubaf@minutes@voting@yes@name}{yes}
\providecaptionname{ngerman}{\tubaf@minutes@voting@yes@name}{ja}

\providecaptionname{english}{\tubaf@minutes@voting@no@name}{no}
\providecaptionname{ngerman}{\tubaf@minutes@voting@no@name}{nein}

\providecaptionname{english}{\tubaf@minutes@voting@abstentions@name}{Abstentions}
\providecaptionname{ngerman}{\tubaf@minutes@voting@abstentions@name}{Enthaltungen}

\newcounter{tubaf@minutes@voting@total}
\newcounter{voting}

\NewDocumentCommand\tubaf@minutes@voting@share{m}{%
    \qty[mode=text, round-mode=places]{\fpeval{#1 / \value{tubaf@minutes@voting@total} * 100}}{\percent}%
}

\newcommand\tubaf@minutes@option[3]{%
    \if@tubaf@minutes@invotingenv\else\ClassError{tubaf-minutes}{Command '\protect\option' can only be used within the 'voting' environment}{}\fi%
    \IfBooleanTF{#1}{}{\addtocounter{tubaf@minutes@voting@total}{#3}}
    \edef\tubaf@minutes@voting@content{%
        \tubaf@minutes@voting@content
        #2 & #3 & \IfBooleanTF{#1}{--}{\tubaf@minutes@voting@share{#3}} \\
    }
}

\NewDocumentCommand\option{s m m}{\tubaf@minutes@option{#1}{#2}{#3}}
\NewDocumentCommand\yes{s m}{\tubaf@minutes@option{#1}{\tubaf@minutes@voting@yes@name}{#2}}
\NewDocumentCommand\no{s m}{\tubaf@minutes@option{#1}{\tubaf@minutes@voting@no@name}{#2}}
\NewDocumentCommand\abstentions{s m}{\tubaf@minutes@option{#1}{\tubaf@minutes@voting@abstentions@name}{#2}}

\newif\if@tubaf@minutes@invotingenv

\NewDocumentEnvironment{voting}{o}{%
    \parskip=0.5\baselineskip
    \@tubaf@minutes@invotingenvtrue
    \refstepcounter{voting}
    \minisec{\IfNoValueTF{#1}{\tubaf@minutes@voting@name}{#1}~\arabic{voting}}
    \def\tubaf@minutes@voting@content{}
    \setcounter{tubaf@minutes@voting@total}{0}
}{
    \parskip=0.5\baselineskip
    \par\nobreak\noindent
    \begin{tblr}[
            label=none,
            entry=none,
            expand=\tubaf@minutes@voting@content,
        ]{
            colspec={X[l]rr},
            rowhead=1,
        }
        \toprule
        \tubaf@minutes@voting@option@name & \tubaf@minutes@voting@votes@name & \tubaf@minutes@voting@share@name \\
        \midrule
        \tubaf@minutes@voting@content
        \bottomrule
    \end{tblr}
    \@tubaf@minutes@invotingenvfalse\par\addvspace{1.5ex}\noindent
}

\NoIndentAfterEnv{voting}

\AtBeginDocument{
    \IfPackageLoadedT{cleveref}{
        \crefname{voting}{\tubaf@minutes@voting@name}{\tubaf@minutes@voting@namepl}
    }
}
