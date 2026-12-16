\NeedsTeXFormat{LaTeX2e}
\ProvidesClass{tubaf-thesis}[2024-04-18 TUBAF class for theses (based on tubaf-report) by Max Weiner]

\DeclareKeys[tubaf-thesis]{
    approved.if = @tubaf@thesis@approved,
}

\SetKeys[tubaf-thesis]{
    approved=false,
}

\DeclareUnknownKeyHandler[tubaf-thesis]{%
    \PassOptionsToClass{\CurrentOption}{tubaf-report}
}

\ProcessKeyOptions[tubaf-thesis]

\LoadClass{tubaf-report}
\RequirePackage{scrbase}
\RequirePackage{tabularray}
\RequirePackage{xstring}

\providecaptionname{english}{\tubaf@thesis@supervisorsname}{\IfSubStr{\tubaf@thesis@supervisors}{\and}{Supervisors}{Supervisor}}
\providecaptionname{ngerman}{\tubaf@thesis@supervisorsname}{Betreuer}

\providecaptionname{english}{\tubaf@thesis@examinersname}{\IfSubStr{\tubaf@thesis@examiners}{\and}{Examiners}{Examiner}}
\providecaptionname{ngerman}{\tubaf@thesis@examinersname}{Prüfer}

\providecaptionname{english}{\tubaf@thesis@reviewersname}{\IfSubStr{\tubaf@thesis@reviewers}{\and}{Revierwers}{Reviewer}}
\providecaptionname{ngerman}{\tubaf@thesis@reviewersname}{Gutachter}

\providecaptionname{english}{\tubaf@thesis@coursename}{Course}
\providecaptionname{ngerman}{\tubaf@thesis@coursename}{Studiengang}

\providecaptionname{english}{\tubaf@thesis@submittedby}{submitted by}
\providecaptionname{ngerman}{\tubaf@thesis@submittedby}{vorgelegt von}

\providecaptionname{english}{\tubaf@thesis@bornon}{born on}
\providecaptionname{ngerman}{\tubaf@thesis@bornon}{geboren am}

\providecaptionname{english}{\tubaf@thesis@submittedto}{submitted to the}
\providecaptionname{ngerman}{\tubaf@thesis@submittedto}{eingereicht der}

\providecaptionname{english}{\tubaf@thesis@approvedby}{approved by the}
\providecaptionname{ngerman}{\tubaf@thesis@approvedby}{genehmigt durch die}

\providecaptionname{english}{\tubaf@thesis@toattain}{to attain the academic degree of}
\providecaptionname{ngerman}{\tubaf@thesis@toattain}{zur Erlangung des akademischen Grades}

\providecaptionname{english}{\tubaf@thesis@dateofsubmission}{Date of submission}
\providecaptionname{ngerman}{\tubaf@thesis@dateofsubmission}{Tag der Einreichung}

\providecaptionname{english}{\tubaf@thesis@dateofaward}{Date of award}
\providecaptionname{ngerman}{\tubaf@thesis@dateofaward}{Tag der Verleihung}

\providecaptionname{english}{\tubaf@thesis@matriculationnumbername}{Matriculation-Number}
\providecaptionname{ngerman}{\tubaf@thesis@matriculationnumbername}{Matrikelnummer}

\providecaptionname{english}{\tubaf@thesis@declarationofauthorshipname}{Declaration of Authorship}
\providecaptionname{ngerman}{\tubaf@thesis@declarationofauthorshipname}{Selbstständigkeitserklärung}

\gdef\tubaf@thesis@supervisors{}
\newcommand{\supervisors}[1]{\gdef\tubaf@thesis@supervisors{#1}}

\gdef\tubaf@thesis@examiners{}
\newcommand{\examiners}[1]{\gdef\tubaf@thesis@examiners{#1}}

\gdef\tubaf@thesis@reviewers{}
\newcommand{\reviewers}[1]{\gdef\tubaf@thesis@reviewers{#1}}

\gdef\tubaf@thesis@course{}
\newcommand{\course}[1]{\gdef\tubaf@thesis@course{#1}}

\gdef\tubaf@thesis@faculty{}
\newcommand{\faculty}[1]{\gdef\tubaf@thesis@faculty{#1}}

\gdef\tubaf@thesis@currentdegree{}
\newcommand{\currentdegree}[1]{\gdef\tubaf@thesis@currentdegree{#1}}

\gdef\tubaf@thesis@attaineddegree{}
\gdef\tubaf@thesis@attaineddegree@short{}
\newcommand{\attaineddegree}[2][]{
    \gdef\tubaf@thesis@attaineddegree{#2}
    \IfArgIsEmpty{#1}{\gdef\tubaf@thesis@attaineddegree@short{#2}}{\gdef\tubaf@thesis@attaineddegree@short{#1}}
}

\gdef\tubaf@thesis@birthdate{}
\newcommand{\birthdate}[1]{\gdef\tubaf@thesis@birthdate{#1}}

\gdef\tubaf@thesis@birthplace{}
\newcommand{\birthplace}[1]{\gdef\tubaf@thesis@birthplace{#1}}

\gdef\tubaf@thesis@matriculationnumber{}
\newcommand{\matriculationnumber}[1]{\gdef\tubaf@thesis@matriculationnumber{#1}}

\newkomafont{faculty}{}
\newkomafont{attaineddegree}{\Large}
\setkomafont{author}{\Large}

\moretitle{
    \let\and\\
    \ifx\tubaf@thesis@faculty\empty\else
    \if@tubaf@thesis@approved
    \tubaf@thesis@approvedby
    \else
    \tubaf@thesis@submittedto
    \fi
    \\[5mm]
    {\usekomafont{faculty}\tubaf@thesis@faculty} \\[5mm]
    \fi
    \ifx\tubaf@thesis@attaineddegree\empty\else
    \tubaf@thesis@toattain \\[5mm]
    {\usekomafont{attaineddegree}\tubaf@thesis@attaineddegree \Ifstr{\tubaf@thesis@attaineddegree@short}{\tubaf@thesis@attaineddegree}{}{\ (\tubaf@thesis@attaineddegree@short)}} \\[5mm]
    \fi
    \tubaf@thesis@submittedby \\[5mm]
    {\usekomafont{author} \ifx\tubaf@thesis@currentdegree\empty\else\tubaf@thesis@currentdegree\ \fi \tubaf@author} \\[5mm]
    \ifx\tubaf@thesis@birthdate\empty\else\tubaf@thesis@bornon\ \tubaf@thesis@birthdate\ \ifx\tubaf@thesis@birthplace\empty\else in \tubaf@thesis@birthplace\fi\fi
}

\titlefoot{
    \let\and\\
    \edef\tubaf@thesis@foot@tablecontent{
        \ifx\tubaf@thesis@supervisors\empty\else
        \noexpand\tubaf@thesis@supervisorsname: & \tubaf@thesis@supervisors \\
        \fi
        \ifx\tubaf@thesis@examiners\empty\else
        \noexpand\tubaf@thesis@examinersname: & \tubaf@thesis@examiners \\
        \fi
        \if@tubaf@thesis@approved
        \ifx\tubaf@thesis@reviewers\empty\else
        \noexpand\tubaf@thesis@reviewersname: & \tubaf@thesis@reviewers \\
        \fi\fi
        \ifx\tubaf@thesis@course\empty\else
        \tubaf@thesis@coursename: & \tubaf@thesis@course \\
        \fi
        \ifx\tubaf@thesis@matriculationnumber\empty\else
        \tubaf@thesis@matriculationnumbername:    & \tubaf@thesis@matriculationnumber     \\
        \fi
        \if@tubaf@thesis@approved
        \tubaf@thesis@dateofaward: & \tubaf@date \\
        \else
        \tubaf@thesis@dateofsubmission: & \tubaf@date \\
        \fi
    }
    \begin{tblr}[expand=\tubaf@thesis@foot@tablecontent]{ll}
        \tubaf@thesis@foot@tablecontent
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

\providecaptionname{ngerman}{\tubaf@thesis@doa@intro}{%
    Hiermit versichere ich, dass ich die vorliegende Arbeit
    \begin{center}
        \large
        \@title
    \end{center}
    selbst und ohne unzulässige Hilfe Dritter und ohne Benutzung anderer als der angegebenen oder zugelassenen Hilfsmittel angefertigt habe.
    Die aus fremden Quellen direkt oder indirekt übernommen Gedanken sind als solche kenntlich gemacht und nachgewiesen.
    Ich versichere, dass die Arbeit den Prinzipien der guten wissenschaftlichen Praxis genügt.
}

\providecaptionname{ngerman}{\tubaf@thesis@doa@aiusage@responsibility}{%
    Ich verantworte die Übernahme jeglicher von mir verwendeter maschinell generierter Passagen vollumfänglich selbst und trage die Verantwortung für eventuell durch die KI generierte fehlerhafte oder verzerrte Inhalte, fehlerhafte Referenzen, Verstöße gegen das Datenschutz- und Urheberrecht oder Plagiate.
    Ich versichere zudem, dass in der vorliegenden Arbeit mein gestalterischer Einfluss überwiegt.
}

\providecaptionname{ngerman}{\tubaf@thesis@doa@aiusage@list}{%
    Ich habe in dieser Arbeit die folgenden KI-Werkzeuge benutzt:
}

\providecaptionname{ngerman}{\tubaf@thesis@doa@aiusage@appendix}{%
    Ich habe sämtliche KI-basierten Hilfsmittel einschließlich der Produktnamen und Verwendungszwecke im Anhang \ref{\tubaf@thesis@doa@aiusage@appendix@ref} angegeben.
}

\providecaptionname{ngerman}{\tubaf@thesis@doa@aiusage@none}{%
    In dieser Arbeit wurden keine KI-generierten Textpassagen oder Inhalte verwendet.
}

\providecaptionname{ngerman}{\tubaf@thesis@doa@outro}{%
    Ich habe die beigefügte Arbeit nicht zum Erwerb eines anderen Leistungsnachweises in gleicher oder ähnlicher Form eingereicht.
    Mir ist bekannt, dass ein Verstoß gegen die genannten Punkte prüfungsrechtliche Konsequenzen hat.
}

\providecaptionname{english}{\tubaf@thesis@doa@intro}{%
    I hereby declare that I have completed this work
    \begin{center}
        \large
        \@title
    \end{center}
    myself, without any unauthorized assistance from third parties and without using any resources other than those specified or permitted.
    Any ideas taken directly or indirectly from external sources have been identified and referenced as such.
    I affirm that the work complies with the principles of good scientific practice.
}

\providecaptionname{english}{\tubaf@thesis@doa@aiusage@none}{%
    No AI-generated text passages or content were used in this work.
}

\providecaptionname{english}{\tubaf@thesis@doa@aiusage@responsibility}{%
    I take full responsibility for any machine-generated passages I have used and am responsible for any incorrect or distorted content, incorrect references, violations of data protection and copyright laws, or plagiarism generated by AI.
    I also assure that my creative influence predominates in this work.
}

\providecaptionname{english}{\tubaf@thesis@doa@aiusage@list}{%
    I have used the following AI tools in this work:
}

\providecaptionname{english}{\tubaf@thesis@doa@aiusage@appendix}{%
    I have listed all AI-based tools used including the product names and their applications in appendix \ref{\tubaf@thesis@doa@aiusage@appendix@ref}.
}

\providecaptionname{english}{\tubaf@thesis@doa@outro}{%
    I have not submitted the attached work to obtain another certificate of achievement in the same or a similar form.
    I am aware that any violation of the above points will have consequences under examination law.
}

\newcommand{\signaturefield}[2][7cm]{%
    \begin{minipage}[t]{#1}
        \raggedleft
        \rule{#1}{0.5pt}\\
        #2
    \end{minipage}
}

\NewDocumentCommand{\makedeclarationofauthorship}{O{\today} O{plain}}{%
    \ClassError{tubaf-thesis}{\textbackslash makedelarationofauthorship is deprecated, use the declarationofauthorship environment instead}{see tubaf-thesis.pdf for more information}
}

\DeclareKeys[tubaf-thesis-doa]{
    date.store = \tubaf@thesis@doa@date,
    place.store = \tubaf@thesis@doa@place,
    author.store = \tubaf@thesis@doa@author,
    author-long.code = \renewcommand\tubaf@thesis@doa@author{\@author},
    pagestyle.store = \tubaf@thesis@doa@pagestyle,
}

\DeclareUnknownKeyHandler[tubaf-thesis-doa]{%
    \ClassError{tubaf-thesis}{unknown option for environment declarationofauthorship}{}
}

\NewDocumentEnvironment{declarationofauthorship}{O{}}{
    \SetKeys[tubaf-thesis-doa]{
        date=\@date,
        place=Freiberg,
        author=\tubaf@shortauthor,
        pagestyle=plain,
    }
    \SetKeys[tubaf-thesis-doa]{#1}
    \chapter*{\tubaf@thesis@declarationofauthorshipname}
    \thispagestyle{\tubaf@thesis@doa@pagestyle}

    \tubaf@thesis@doa@intro\par
}{
    \par
    \tubaf@thesis@doa@outro\par

    \vspace{2cm}
    \noindent \tubaf@thesis@doa@place, \tubaf@thesis@doa@date \hfill \signaturefield{\tubaf@thesis@doa@author}\\
    \cleardoublepage
}

\NewDocumentCommand{\aiusagenone}{}{\tubaf@thesis@doa@aiusage@none}
\NewDocumentEnvironment{aiusagelist}{}{\tubaf@thesis@doa@aiusage@responsibility\tubaf@thesis@doa@aiusage@list\itemize}{\enditemize}
\NewDocumentCommand{\aiusageappendix}{m}{%
    \tubaf@thesis@doa@aiusage@responsibility
    \def\tubaf@thesis@doa@aiusage@appendix@ref{#1}%
    \tubaf@thesis@doa@aiusage@appendix%
}
